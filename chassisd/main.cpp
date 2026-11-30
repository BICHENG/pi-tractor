#include "chassisd.h"
#include "config.h"

#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace {

struct Args {
    std::filesystem::path config = "/root/config/chassis.ini";
    std::filesystem::path socket = "/run/a733-chassis.sock";
    bool self_check = false;
    bool stop_outputs = false;
};

volatile std::sig_atomic_t stop_requested = 0;
int server_fd = -1;

void request_stop(int)
{
    stop_requested = 1;
    if (server_fd >= 0) {
        ::shutdown(server_fd, SHUT_RDWR);
    }
}

Args parse_args(int argc, char** argv)
{
    Args args;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            args.config = argv[++i];
        } else if (arg == "--socket" && i + 1 < argc) {
            args.socket = argv[++i];
        } else if (arg == "--self-check") {
            args.self_check = true;
        } else if (arg == "--stop-outputs") {
            args.stop_outputs = true;
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "usage: chassisd [--config PATH] [--socket PATH] [--self-check] [--stop-outputs]\n";
            std::exit(0);
        } else {
            throw std::runtime_error("unknown argument: " + arg);
        }
    }
    return args;
}

void check_syscall(bool ok, const std::string& action)
{
    if (!ok) {
        throw std::runtime_error(action + ": " + std::strerror(errno));
    }
}

std::string read_request(int client)
{
    std::string request;
    char buffer[256];
    while (request.find('\n') == std::string::npos && request.size() < 4096) {
        const auto n = ::read(client, buffer, sizeof(buffer));
        if (n < 0) {
            throw std::runtime_error(std::string("read: ") + std::strerror(errno));
        }
        if (n == 0) {
            break;
        }
        request.append(buffer, static_cast<size_t>(n));
    }
    return request.substr(0, request.find_first_of("\r\n"));
}

void write_all(int fd, const std::string& text)
{
    size_t written = 0;
    while (written < text.size()) {
        const auto n = ::write(fd, text.data() + written, text.size() - written);
        if (n < 0) {
            throw std::runtime_error(std::string("write: ") + std::strerror(errno));
        }
        written += static_cast<size_t>(n);
    }
}

int run_socket(ChassisDaemon& daemon, const std::filesystem::path& path)
{
    daemon.start();
    const int server = ::socket(AF_UNIX, SOCK_STREAM, 0);
    check_syscall(server >= 0, "socket");
    server_fd = server;

    ::unlink(path.c_str());
    sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    const auto socket_path = path.string();
    if (socket_path.size() >= sizeof(addr.sun_path)) {
        throw std::runtime_error("socket path too long");
    }
    std::strncpy(addr.sun_path, socket_path.c_str(), sizeof(addr.sun_path) - 1);

    check_syscall(::bind(server, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0, "bind");
    check_syscall(::listen(server, 8) == 0, "listen");
    std::cout << "chassisd socket=" << socket_path << '\n';

    while (!stop_requested) {
        const int client = ::accept(server, nullptr, nullptr);
        if (client < 0) {
            if (stop_requested || errno == EINTR || errno == EINVAL) {
                break;
            }
            const auto message = std::string("accept: ") + std::strerror(errno);
            ::close(server);
            server_fd = -1;
            throw std::runtime_error(message);
        }
        try {
            const auto response = daemon.handle_command(read_request(client)) + "\n";
            write_all(client, response);
        } catch (const std::exception& exc) {
            std::cerr << "client error: " << exc.what() << '\n';
        }
        ::close(client);
    }

    daemon.stop_outputs();
    daemon.stop();
    ::close(server);
    server_fd = -1;
    ::unlink(path.c_str());
    return 0;
}

}  // namespace

int main(int argc, char** argv)
{
    try {
        std::signal(SIGPIPE, SIG_IGN);
        std::signal(SIGINT, request_stop);
        std::signal(SIGTERM, request_stop);
        const auto args = parse_args(argc, argv);
        ChassisDaemon daemon(args.config, load_config(args.config));
        if (args.self_check) {
            std::cout << daemon.self_check() << '\n';
            return 0;
        }
        if (args.stop_outputs) {
            daemon.stop_outputs();
            std::cout << "stop_outputs=ok\n";
            return 0;
        }
        return run_socket(daemon, args.socket);
    } catch (const std::exception& exc) {
        std::cerr << "error: " << exc.what() << '\n';
        return 1;
    }
}
