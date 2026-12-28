#pragma once

#include <cstdint>
#include <cstddef>
#include <deque>
#include <string>

namespace rp2040 {

// Bridges emulated RP2040 USB CDC (or UART0) to either:
//   - Host stdin/stdout (raw interactive terminal or piped automated script)
//   - A Linux PTY (/dev/pts/N) so TMS99000/tools/ti990_mux.py can attach directly!
class ConsoleBridge {
public:
    enum class Mode {
        STDIO,
        PTY,
        BUFFER_ONLY
    };

    ConsoleBridge();
    ~ConsoleBridge();

    bool init_stdio(bool raw_tty);
    bool init_pty(std::string *out_slave_path);
    void init_buffer_only();
    void shutdown();

    // Device -> Host
    void tx_bytes(const uint8_t *data, size_t len);
    void tx_byte(uint8_t b);

    // Host -> Device
    void poll_input();
    bool has_rx() const { return !rx_queue_.empty(); }
    size_t rx_available() const { return rx_queue_.size(); }
    size_t pop_rx(uint8_t *out, size_t max_len);

    // Programmatic injection / capture (useful for scripted tests & --script)
    void inject_rx(const std::string &s);
    const std::string &captured_tx() const { return capture_buf_; }
    void set_capture(bool on) { capture_enabled_ = on; }

    Mode mode() const { return mode_; }
    const std::string &pty_path() const { return pty_path_; }

    // Ctrl-] exits interactive raw terminal cleanly
    bool exit_requested() const { return exit_requested_; }

private:
    Mode mode_ = Mode::BUFFER_ONLY;
    int  pty_master_fd_ = -1;
    std::string pty_path_;
    bool raw_tty_active_ = false;
    bool exit_requested_ = false;
    bool capture_enabled_ = false;
    std::string capture_buf_;
    std::deque<uint8_t> rx_queue_;
};

} // namespace rp2040
