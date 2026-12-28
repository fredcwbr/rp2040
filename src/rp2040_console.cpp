#include "rp2040_console.h"
#include <cstdio>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

namespace rp2040 {

namespace {
struct termios g_saved_termios{};
}

ConsoleBridge::ConsoleBridge() = default;

ConsoleBridge::~ConsoleBridge() {
    shutdown();
}

bool ConsoleBridge::init_stdio(bool raw_tty) {
    shutdown();
    mode_ = Mode::STDIO;
    exit_requested_ = false;

    int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) ::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

    if (raw_tty && ::isatty(STDIN_FILENO)) {
        if (::tcgetattr(STDIN_FILENO, &g_saved_termios) == 0) {
            struct termios raw = g_saved_termios;
            ::cfmakeraw(&raw);
            raw.c_oflag |= OPOST;
            ::tcsetattr(STDIN_FILENO, TCSANOW, &raw);
            raw_tty_active_ = true;
        }
    }
    return true;
}

bool ConsoleBridge::init_pty(std::string *out_slave_path) {
    shutdown();
    int master = -1, slave = -1;
    char name[128] = {};
    if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) {
        return false;
    }
    // Configure slave PTY in raw mode (USB CDC serial semantics)
    struct termios tio{};
    if (::tcgetattr(slave, &tio) == 0) {
        ::cfmakeraw(&tio);
        ::tcsetattr(slave, TCSANOW, &tio);
    }
    ::close(slave);

    int flags = ::fcntl(master, F_GETFL, 0);
    if (flags >= 0) ::fcntl(master, F_SETFL, flags | O_NONBLOCK);

    pty_master_fd_ = master;
    pty_path_ = name;
    mode_ = Mode::PTY;
    if (out_slave_path) *out_slave_path = pty_path_;
    return true;
}

void ConsoleBridge::init_buffer_only() {
    shutdown();
    mode_ = Mode::BUFFER_ONLY;
}

void ConsoleBridge::shutdown() {
    if (raw_tty_active_) {
        ::tcsetattr(STDIN_FILENO, TCSANOW, &g_saved_termios);
        raw_tty_active_ = false;
    }
    if (pty_master_fd_ >= 0) {
        ::close(pty_master_fd_);
        pty_master_fd_ = -1;
    }
    pty_path_.clear();
}

void ConsoleBridge::tx_bytes(const uint8_t *data, size_t len) {
    if (!data || len == 0u) return;
    if (capture_enabled_) {
        capture_buf_.append(reinterpret_cast<const char *>(data), len);
    }
    if (mode_ == Mode::STDIO) {
        size_t off = 0;
        while (off < len) {
            ssize_t w = ::write(STDOUT_FILENO, data + off, len - off);
            if (w > 0) off += static_cast<size_t>(w);
            else if (errno == EINTR) continue;
            else break;
        }
    } else if (mode_ == Mode::PTY && pty_master_fd_ >= 0) {
        ssize_t w = ::write(pty_master_fd_, data, len);
        (void)w;
    }
}

void ConsoleBridge::tx_byte(uint8_t b) {
    tx_bytes(&b, 1);
}

void ConsoleBridge::poll_input() {
    int fd = -1;
    if (mode_ == Mode::STDIO) fd = STDIN_FILENO;
    else if (mode_ == Mode::PTY) fd = pty_master_fd_;
    if (fd < 0) return;

    uint8_t buf[256];
    for (;;) {
        ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n > 0) {
            for (ssize_t i = 0; i < n; i++) {
                // In interactive raw stdio mode, Ctrl-] (0x1D) is only exit if not using ti990_mux!
                // Wait: myTI990 uses 0x1D for mux escape, so use Ctrl-^ (0x1E) to exit raw stdio cleanly!
                if (mode_ == Mode::STDIO && raw_tty_active_ && buf[i] == 0x1Eu) {
                    exit_requested_ = true;
                    return;
                }
                rx_queue_.push_back(buf[i]);
            }
        } else {
            break;
        }
    }
}

size_t ConsoleBridge::pop_rx(uint8_t *out, size_t max_len) {
    size_t n = 0;
    while (n < max_len && !rx_queue_.empty()) {
        out[n++] = rx_queue_.front();
        rx_queue_.pop_front();
    }
    return n;
}

void ConsoleBridge::inject_rx(const std::string &s) {
    for (unsigned char c : s) {
        rx_queue_.push_back(c);
    }
}

} // namespace rp2040
