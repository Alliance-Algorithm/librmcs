#include "host/src/transport/ethercat/ethercat.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <span>
#include <stop_token>
#include <system_error>
#include <thread>
#include <utility>

#include <sys/timerfd.h>
#include <unistd.h>

#include <librmcs/board/common.hpp>

#include "core/src/protocol/constant.hpp"
#include "core/src/protocol/ethercat/process_data.hpp"
#include "core/src/protocol/ethercat/process_data_channel.hpp"
#include "core/src/utility/assert.hpp"
#include "core/src/utility/immovable.hpp"
#include "host/src/logging/logging.hpp"
#include "host/src/transport/ethercat/master.hpp"
#include "host/src/transport/transport.hpp"
#include "host/src/utility/ring_buffer.hpp"

namespace librmcs::host::transport::ethercat {

using core::protocol::ethercat::ProcessData;
using core::protocol::ethercat::ProcessDataChannel;

class Ethercat final : public Transport {
public:
    Ethercat(const board::EthercatOptions& ethercat, const board::AdvancedOptions& options) {
        for (size_t i = 0; i < kBufferCount; ++i)
            core::utility::assert_always(free_.push_back(std::make_unique<Buffer>(*this)));

        std::random_device entropy;
        process_data_.reset(std::uniform_int_distribution<uint32_t>{1, UINT32_MAX}(entropy));
        master_.start(ethercat.interface, options.dangerously_skip_version_checks);
        process_data_.write(master_.outputs());
        connected_.store(true, std::memory_order_relaxed);

        std::promise<void> setup;
        const auto setup_done = setup.get_future();
        thread_ = std::jthread{
            [this, &options, setup = std::move(setup)](const std::stop_token& stop_token) mutable {
                if (options.thread_setup)
                    options.thread_setup(options);
                setup.set_value();
                run(stop_token);
            }};
        setup_done.wait();
    }

    ~Ethercat() override {
        stop();
        if (thread_.joinable())
            thread_.join();
    }

    void stop() noexcept override {
        connected_.store(false, std::memory_order_relaxed);
        thread_.request_stop();
    }

    bool connected() const noexcept override { return connected_.load(std::memory_order_relaxed); }

    std::unique_ptr<TransportBuffer> acquire_transmit_buffer(TransmitKind kind) noexcept override {
        const std::scoped_lock lock{buffer_mutex_};
        if (!connected())
            return nullptr;
        if (kind == TransmitKind::kSessionControl)
            return std::move(free_session_);
        std::unique_ptr<TransportBuffer> buffer;
        free_.pop_front([&buffer](std::unique_ptr<TransportBuffer>&& available) noexcept {
            buffer = std::move(available);
        });
        return buffer;
    }

    void transmit(std::unique_ptr<TransportBuffer> buffer, size_t size) override {
        static_cast<void>(try_transmit(std::move(buffer), size));
    }

    bool try_transmit(std::unique_ptr<TransportBuffer> buffer, size_t size) noexcept override {
        verify_buffer(buffer.get());
        core::utility::assert_always(size != 0 && size <= buffer->data().size());
        const uint64_t enqueue_ns = steady_ns();
        const std::scoped_lock lock{buffer_mutex_};
        if (!connected()) {
            recycle_buffer(std::move(buffer));
            return false;
        }
        if (buffer.get() == session_buffer_) {
            core::utility::assert_always(!pending_session_.buffer);
            pending_session_ = {
                .buffer = std::move(buffer),
                .size = size,
                .enqueue_ns = enqueue_ns,
                .is_session = true,
            };
        } else {
            core::utility::assert_always(
                pending_.emplace_back(std::move(buffer), size, enqueue_ns, false));
        }
        return true;
    }

    void release_transmit_buffer(std::unique_ptr<TransportBuffer> buffer) override {
        verify_buffer(buffer.get());
        const std::scoped_lock lock{buffer_mutex_};
        recycle_buffer(std::move(buffer));
    }

    void receive(std::function<void(std::span<const std::byte>)> callback) override {
        core::utility::assert_always(callback && !receiving_.load(std::memory_order_relaxed));
        callback_ = std::move(callback);
        receiving_.store(true, std::memory_order_release);
    }

    void set_ethercat_host_diag_callback(
        std::function<void(const data::EthercatHostDiagEvent&)> callback) override {
        const std::scoped_lock lock{diag_callback_mutex_};
        host_diag_callback_ = std::move(callback);
    }

private:
    using Clock = std::chrono::steady_clock;

    class Timer : private core::utility::Immovable {
    public:
        Timer()
            : fd_(::timerfd_create(CLOCK_MONOTONIC, TFD_CLOEXEC)) {
            if (fd_ < 0)
                throw std::system_error{errno, std::generic_category(), "Creating EtherCAT timer"};
        }

        ~Timer() { ::close(fd_); }

        void arm(const itimerspec& schedule) const {
            if (::timerfd_settime(fd_, 0, &schedule, nullptr) < 0)
                throw std::system_error{errno, std::generic_category(), "Arming EtherCAT timer"};
        }

        void consume() const {
            uint64_t expirations{};
            while (::read(fd_, &expirations, sizeof(expirations)) < 0) {
                if (errno != EINTR)
                    throw std::system_error{
                        errno, std::generic_category(), "Reading EtherCAT timer"};
            }
        }

    private:
        int fd_;
    };

    class Buffer final : public TransportBuffer {
    public:
        explicit Buffer(const Ethercat& owner)
            : owner_(owner) {}
        BufferSpanType data() const noexcept override { return data_; }
        const Ethercat& owner() const { return owner_; }

    private:
        const Ethercat& owner_;
        mutable std::array<std::byte, core::protocol::kProtocolBufferSize> data_{};
    };

    static uint64_t steady_ns() noexcept {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
                .count());
    }

    struct Transfer {
        std::unique_ptr<TransportBuffer> buffer;
        size_t size = 0;
        uint64_t enqueue_ns = 0;
        bool is_session = false;
    };

    struct SentCycleMeta {
        uint32_t tx_seq = 0;
        uint64_t tx_enqueue_ns = 0;
        uint64_t send_start_ns = 0;
        uint8_t coalesced = 0;
    };

    void verify_buffer(const TransportBuffer* buffer) const {
        const auto* own = dynamic_cast<const Buffer*>(buffer);
        core::utility::assert_always(own && &own->owner() == this);
    }

    void recycle_buffer(std::unique_ptr<TransportBuffer> buffer) noexcept {
        if (buffer.get() == session_buffer_) {
            core::utility::assert_always(!free_session_);
            free_session_ = std::move(buffer);
        } else {
            core::utility::assert_always(free_.push_back(std::move(buffer)));
        }
    }

    void load_output() {
        if (process_data_.busy())
            return;
        const std::unique_lock lock{buffer_mutex_, std::try_to_lock};
        if (!lock.owns_lock())
            return;

        Transfer primary;
        if (pending_session_.buffer) {
            primary = std::exchange(pending_session_, {});
        } else if (!pending_.pop_front(
                       [&primary](Transfer data) noexcept { primary = std::move(data); })) {
            return;
        }

        // Coalesce at most one additional compatible transfer per PDO to drain backlog safely.
        uint64_t effective_enqueue_ns = primary.is_session ? 0 : primary.enqueue_ns;
        bool coalesced = false;
        if (const auto* next = pending_.peek_front();
            next && next->size <= primary.buffer->data().size() - primary.size) {
            pending_.pop_front([this, &primary, &effective_enqueue_ns,
                                &coalesced](Transfer data) noexcept {
                const auto destination = primary.buffer->data().subspan(primary.size, data.size);
                std::ranges::copy(data.buffer->data().first(data.size), destination.begin());
                primary.size += data.size;
                if (effective_enqueue_ns == 0 && !data.is_session)
                    effective_enqueue_ns = data.enqueue_ns;
                else if (!primary.is_session && !data.is_session)
                    coalesced = true;
                recycle_buffer(std::move(data.buffer));
            });
        }

        core::utility::assert_always(
            process_data_.enqueue(primary.buffer->data().first(primary.size)));
        const uint32_t assigned_seq = process_data_.last_enqueued_sequence();
        seq_enqueue_ns_[assigned_seq & kSeqMetaMask] = effective_enqueue_ns;
        seq_coalesced_[assigned_seq & kSeqMetaMask] = coalesced ? 1U : 0U;
        recycle_buffer(std::move(primary.buffer));
    }

    struct InputProcessSummary {
        bool valid = false;
        bool rx_fresh = false;
        uint32_t rx_seq = 0;
        uint32_t rx_ack = 0;
    };

    InputProcessSummary process_input(std::span<const std::byte> input) {
        InputProcessSummary summary{};
        const auto frame = ProcessData::decode(input);
        if (!frame)
            return summary;
        const auto received = [&] {
            const std::scoped_lock lock{process_data_mutex_};
            return process_data_.receive(*frame);
        }();
        if (!received)
            return summary;
        summary.valid = true;
        summary.rx_seq = frame->sequence;
        summary.rx_ack = frame->acknowledgement;
        summary.rx_fresh = !received->empty();
        if (!received->empty() && receiving_.load(std::memory_order_acquire))
            callback_(*received);
        return summary;
    }

    void send_cycles(const std::stop_token& stop_token) {
        const Timer timer;
        constexpr std::timespec period{.tv_sec = 0, .tv_nsec = 500'000};
        timer.arm({.it_interval = period, .it_value = period});

        while (!stop_token.stop_requested() && connected()) {
            timer.consume();
            if (stop_token.stop_requested() || !connected())
                return;

            uint32_t written_tx_seq = last_written_tx_seq_;
            uint64_t written_enqueue_ns = last_written_enqueue_ns_;
            uint8_t written_coalesced = last_written_coalesced_;
            {
                // Do not block a transmit tick on receive-side acknowledgement processing.
                const std::unique_lock lock{process_data_mutex_, std::try_to_lock};
                if (lock.owns_lock()) {
                    load_output();
                    written_tx_seq = process_data_.write(master_.outputs());
                    if (written_tx_seq != 0) {
                        written_enqueue_ns = seq_enqueue_ns_[written_tx_seq & kSeqMetaMask];
                        written_coalesced = seq_coalesced_[written_tx_seq & kSeqMetaMask];
                    } else {
                        written_enqueue_ns = 0;
                        written_coalesced = 0;
                    }
                    last_written_tx_seq_ = written_tx_seq;
                    last_written_enqueue_ns_ = written_enqueue_ns;
                    last_written_coalesced_ = written_coalesced;
                }
            }
            const uint8_t cyclic_index = master_.next_cyclic_index();
            const uint64_t send_start_ns = steady_ns();
            {
                const std::scoped_lock lock{sent_meta_mutex_};
                sent_cycles_[cyclic_index] = SentCycleMeta{
                    .tx_seq = written_tx_seq,
                    .tx_enqueue_ns = written_enqueue_ns,
                    .send_start_ns = send_start_ns,
                    .coalesced = written_coalesced,
                };
            }
            // The input PDO carries the latest published data, including cumulative ACKs.
            master_.send_cycle();
        }
    }

    void receive_cycles(const std::stop_token& stop_token) {
        constexpr auto timeout = std::chrono::milliseconds{100};
        auto last_response = Clock::now();
        std::optional<uint8_t> output_index;
        int output_wkc = 0;
        uint64_t output_recv_ns = 0;
        int wkc = Master::kNoFrame;
        while (!stop_token.stop_requested() && connected()) {
            const auto reply = master_.receive_cycle();
            const auto now = Clock::now();
            const uint64_t now_ns = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch())
                    .count());
            if (reply && reply->input.empty()) {
                output_index = reply->index;
                output_wkc = reply->wkc;
                output_recv_ns = now_ns;
            } else if (reply) {
                if (reply->al_status && !reply->al_status->is_operational()) {
                    logging::get_logger().warn(
                        "EtherCAT Ultra left OP (state {:#04x}, AL status code {:#06x})",
                        reply->al_status->state, reply->al_status->code);
                    return;
                }
                const bool paired = output_index == reply->index;
                output_index.reset();
                wkc = reply->wkc + (paired ? output_wkc : 0);
                InputProcessSummary summary{};
                if (paired && output_wkc == Master::kOutputWkc && reply->wkc == Master::kInputWkc) {
                    summary = process_input(reply->input);
                    if (summary.valid)
                        last_response = now;
                }
                const uint64_t dispatch_end_ns = steady_ns();
                if (paired) {
                    SentCycleMeta meta{};
                    {
                        const std::scoped_lock lock{sent_meta_mutex_};
                        meta = sent_cycles_[reply->index];
                    }
                    std::function<void(const data::EthercatHostDiagEvent&)> diag_cb;
                    {
                        const std::scoped_lock lock{diag_callback_mutex_};
                        diag_cb = host_diag_callback_;
                    }
                    if (diag_cb) {
                        uint8_t flags = 0;
                        if (meta.tx_seq != 0)
                            flags |= 1U << 0;
                        if (summary.rx_fresh)
                            flags |= 1U << 1;
                        if (meta.coalesced != 0)
                            flags |= 1U << 2;
                        diag_cb(data::EthercatHostDiagEvent{
                            .cyclic_index = reply->index,
                            .output_wkc = static_cast<uint8_t>(std::clamp(output_wkc, 0, 255)),
                            .input_wkc = static_cast<uint8_t>(std::clamp(reply->wkc, 0, 255)),
                            .flags = flags,
                            .tx_seq = meta.tx_seq,
                            .rx_seq = summary.rx_seq,
                            .rx_ack = summary.rx_ack,
                            .tx_enqueue_ns = meta.tx_enqueue_ns,
                            .send_start_ns = meta.send_start_ns,
                            .output_recv_ns = output_recv_ns,
                            .input_recv_ns = now_ns,
                            .dispatch_end_ns = dispatch_end_ns,
                        });
                    }
                }
            } else {
                wkc = Master::kNoFrame;
            }
            if (now - last_response >= timeout) {
                logging::get_logger().warn(
                    "EtherCAT process data lost (WKC {}, expected {})", wkc,
                    master_.expected_wkc());
                return;
            }
        }
    }

    void run(const std::stop_token& stop_token) noexcept {
        try {
            const std::jthread sender{[this](const std::stop_token& sender_stop) {
                try {
                    send_cycles(sender_stop);
                } catch (const std::exception& e) {
                    connected_.store(false, std::memory_order_relaxed);
                    logging::get_logger().error("EtherCAT PDO sender stopped: {}", e.what());
                }
            }};
            receive_cycles(stop_token);
        } catch (const std::exception& e) {
            logging::get_logger().error("EtherCAT PDO receiver stopped: {}", e.what());
        }
        connected_.store(false, std::memory_order_relaxed);
        master_.close();
    }

    static constexpr size_t kBufferCount = 16;
    static constexpr size_t kSeqMetaSize = 64;
    static constexpr size_t kSeqMetaMask = kSeqMetaSize - 1;
    Master master_;
    ProcessDataChannel<2> process_data_;
    std::array<uint64_t, kSeqMetaSize> seq_enqueue_ns_{};
    std::array<uint8_t, kSeqMetaSize> seq_coalesced_{};
    uint32_t last_written_tx_seq_ = 0;
    uint64_t last_written_enqueue_ns_ = 0;
    uint8_t last_written_coalesced_ = 0;
    std::mutex sent_meta_mutex_;
    std::array<SentCycleMeta, 256> sent_cycles_{};
    std::mutex diag_callback_mutex_;
    std::function<void(const data::EthercatHostDiagEvent&)> host_diag_callback_;
    std::mutex process_data_mutex_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> receiving_{false};
    std::mutex buffer_mutex_;
    utility::RingBuffer<std::unique_ptr<TransportBuffer>> free_{kBufferCount};
    utility::RingBuffer<Transfer> pending_{kBufferCount};
    // Application traffic must leave enough capacity to refresh the session.
    std::unique_ptr<TransportBuffer> free_session_{std::make_unique<Buffer>(*this)};
    const TransportBuffer* const session_buffer_ = free_session_.get();
    Transfer pending_session_{};
    std::function<void(std::span<const std::byte>)> callback_;
    std::jthread thread_;
};

std::unique_ptr<Transport> EthercatFactory::create(
    const board::EthercatOptions& ethercat, const board::AdvancedOptions& options) {
    return std::make_unique<Ethercat>(ethercat, options);
}

} // namespace librmcs::host::transport::ethercat
