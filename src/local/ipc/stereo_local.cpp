// SPDX-License-Identifier: Apache-2.0
#include "stereo_local.hpp"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <stdexcept>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

namespace cambold_ipc
{
namespace
{
struct Shared
{
    std::uint64_t guard;
    StereoFrameInfo info;
};
struct Reply
{
    std::int32_t status;
    std::uint32_t bytes;
    char message[128];
};
// Control v5 appends cx; frame leases and frame metadata remain v2.
constexpr std::uint32_t control_version = 5;
struct LegacySettings {
    std::uint32_t mode=0, frame_rate=0, projection=0;
    float focal_px=0, vertical_fov=180, cy=0;
};
static_assert(sizeof(LegacySettings)+sizeof(float)==sizeof(StereoSettings));
LegacySettings legacy_settings(const StereoSettings& s) {
    return {s.mode,s.frame_rate,s.projection,s.focal_px,s.vertical_fov,s.cy};
}
struct ControlRequest
{
    std::uint32_t magic = stereo_magic, version = control_version, operation = 1;
    StereoSettings settings;
};
struct ControlReply
{
    std::uint32_t magic = stereo_magic, version = control_version;
    std::int32_t status = 0;
    StereoSettings settings;
    std::uint32_t enabled = 0, mode_count = 0;
    char message[256]{};
};
sockaddr_un address(const std::string &path)
{
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (path.size() >= sizeof(a.sun_path))
        throw std::runtime_error("Stereo IPC path too long");
    std::memcpy(a.sun_path, path.c_str(), path.size() + 1);
    return a;
}
void close_fd(int &fd)
{
    if (fd >= 0)
        ::close(fd);
    fd = -1;
}
std::uint64_t monotonic_ns()
{
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return std::uint64_t(t.tv_sec) * 1000000000ull + t.tv_nsec;
}
void reply(int socket, int status, int memory, std::size_t memory_size)
{
    Reply r{};
    r.status = status;
    r.bytes = std::uint32_t(memory_size);
    if (status)
        std::snprintf(r.message, sizeof(r.message),
                      "Capture stereo unavailable (%d): check calibration, model and frame rate",
                      status);
    iovec io{&r, sizeof(r)};
    msghdr msg{};
    msg.msg_iov = &io;
    msg.msg_iovlen = 1;
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
    if (!status)
    {
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        auto *c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SCM_RIGHTS;
        c->cmsg_len = CMSG_LEN(sizeof(int));
        std::memcpy(CMSG_DATA(c), &memory, sizeof(int));
    }
    (void)sendmsg(socket, &msg, MSG_NOSIGNAL);
}
} // namespace
StereoServer::StereoServer(Lease lease, Latest latest, std::size_t capacity, const std::string &path, Configure configure)
    : lease_(std::move(lease)), latest_(std::move(latest)), path_(path),
      configure_(std::move(configure))
{
    try
    {
        if (!capacity || capacity > UINT32_MAX - sizeof(Shared))
            throw std::runtime_error("Invalid board-provided stereo capacity");
        memory_size_ = sizeof(Shared) + capacity;
        memory_ = int(syscall(SYS_memfd_create, "cambold-rectified-depth", 1));
        if (memory_ < 0 || ftruncate(memory_, memory_size_))
            throw std::runtime_error("Cannot allocate stereo shared memory");
        mapping_ = mmap(nullptr, memory_size_, PROT_READ | PROT_WRITE, MAP_SHARED, memory_, 0);
        if (mapping_ == MAP_FAILED)
        {
            mapping_ = nullptr;
            throw std::runtime_error("Cannot map stereo shared memory");
        }
        listener_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        auto a = address(path_);
        unlink(path_.c_str());
        if (listener_ < 0 || bind(listener_, reinterpret_cast<sockaddr *>(&a), sizeof(a)) ||
            listen(listener_, 4))
            throw std::runtime_error("Cannot listen on " + path_);
        chmod(path_.c_str(), 0666);
        thread_ = std::thread(&StereoServer::run, this);
    }
    catch (...)
    {
        if (mapping_)
            munmap(mapping_, memory_size_);
        close_fd(memory_);
        close_fd(listener_);
        throw;
    }
}
StereoServer::~StereoServer()
{
    stop_ = true;
    if (thread_.joinable())
        thread_.join();
    close_fd(listener_);
    if (mapping_)
        munmap(mapping_, memory_size_);
    close_fd(memory_);
    unlink(path_.c_str());
}
void StereoServer::run()
{
    std::vector<int> peers;
    std::uint64_t revision = 0, guard = 0;
    bool lease_dense = true, lease_diagnostic = false;
    while (!stop_)
    {
        pollfd listen{listener_, POLLIN, 0};
        poll(&listen, 1, 5);
        // Release disconnected consumers before accepting a configuration request
        // (including an immediate restart after STOP).
        for (auto i = peers.begin(); i != peers.end();)
        {
            pollfd p{*i, POLLIN | POLLRDHUP, 0};
            poll(&p, 1, 0);
            if (p.revents & POLLIN)
            {
                std::uint32_t request[3]{};
                Reply response{};
                const auto size = recv(*i, request, sizeof(request), MSG_TRUNC);
                response.status = size != sizeof(request) || request[0] != stereo_magic ||
                                          request[1] != stereo_version || request[2] > 1 || lease_diagnostic
                                      ? -EINVAL
                                  : peers.size() > 1 && bool(request[2]) != lease_dense
                                      ? -EBUSY
                                      : lease_(true, request[2] != 0, false);
                if (!response.status)
                    lease_dense = request[2] != 0;
                (void)send(*i, &response, sizeof(response), MSG_NOSIGNAL);
            }
            if (p.revents & (POLLHUP | POLLRDHUP | POLLERR | POLLNVAL))
            {
                close(*i);
                i = peers.erase(i);
            }
            else
                ++i;
        }
        if (peers.empty() && demand_.exchange(false))
        {
            (void)lease_(false, lease_dense, lease_diagnostic);
            revision = 0;
        }
        if (listen.revents & POLLIN)
        {
            int peer = accept4(listener_, nullptr, nullptr, SOCK_CLOEXEC);
            if (peer >= 0)
            {
                pollfd p{peer, POLLIN, 0};
                ControlRequest request{};
                const auto bytes =
                    poll(&p, 1, 200) > 0 ? recv(peer, &request, sizeof(request), MSG_TRUNC) : -1;
                const bool frame_lease = bytes == sizeof(std::uint32_t) * 2 || bytes == sizeof(std::uint32_t) * 3;
                if (request.magic != stereo_magic ||
                    (frame_lease ? request.version != stereo_version :
                         request.version != control_version && request.version != 4 && request.version != 3))
                {
                    close(peer);
                }
                else if (bytes == sizeof(std::uint32_t) * 2 || bytes == sizeof(std::uint32_t) * 3)
                {
                    // The old two-word handshake requests dense RGB-D. A third word
                    // selects rectification-only (0) or dense (1) for the SLAM lease.
                    const bool dense = bytes == sizeof(std::uint32_t) * 2 || request.operation == 1;
                    const bool diagnostic = bytes == sizeof(std::uint32_t) * 3 && request.operation == 2;
                    const int result = bytes == sizeof(std::uint32_t) * 3 && request.operation > 2
                                           ? -EINVAL
                                       : peers.empty()        ? lease_(true, dense, diagnostic)
                                       : dense == lease_dense && diagnostic == lease_diagnostic ? 0
                                                              : -EBUSY;
                    if (!result) {
                        lease_dense = dense;
                        lease_diagnostic = diagnostic;
                    }
                    reply(peer, result, memory_, memory_size_);
                    if (!result)
                    {
                        peers.push_back(peer);
                        demand_ = true;
                    }
                    else
                        close(peer);
                }
                else if (bytes == sizeof(request) ||
                         ((request.version == 3 || request.version == 4) && bytes == sizeof(request)-sizeof(float)))
                {
                    ControlReply response;
                    StereoConfiguration configuration;
                    std::string error;
                    try
                    {
                        if (request.operation != 1 && request.operation != 2)
                        {
                            response.status = -EINVAL;
                            error = "Invalid camera configuration operation";
                        }
                        else if (!configure_)
                        {
                            response.status = -ENOTSUP;
                            error = "Capture service has no camera configuration support";
                        }
                        else
                            response.status =
                                configure_(request.operation == 2 ? &request.settings : nullptr,
                                           configuration, error);
                    }
                    catch (const std::exception &e)
                    {
                        response.status = -EIO;
                        error = e.what();
                    }
                    std::snprintf(response.message, sizeof(response.message), "%s", error.c_str());
                    if (request.version == 3)
                    {
                        // Compatibility with the former fixed-size on-board protocol.
                        struct LegacyConfiguration {
                            LegacySettings settings;
                            std::uint32_t enabled = 0, mode_count = 0;
                            std::array<StereoMode, 32> modes{};
                        };
                        struct LegacyReply {
                            std::uint32_t magic = stereo_magic, version = 3;
                            std::int32_t status = 0;
                            LegacyConfiguration configuration;
                            char message[256]{};
                        } legacy;
                        legacy.status = response.status;
                        if (configuration.modes.size() > legacy.configuration.modes.size())
                            legacy.status = -EOVERFLOW;
                        else {
                            legacy.configuration.settings = legacy_settings(configuration.settings);
                            legacy.configuration.enabled = configuration.enabled;
                            legacy.configuration.mode_count = configuration.modes.size();
                            std::copy(configuration.modes.begin(), configuration.modes.end(),
                                      legacy.configuration.modes.begin());
                        }
                        std::memcpy(legacy.message, response.message, sizeof(legacy.message));
                        (void)send(peer, &legacy, sizeof(legacy), MSG_NOSIGNAL);
                    }
                    else if (request.version == 4)
                    {
                        struct LegacyReply {
                            std::uint32_t magic=stereo_magic, version=4;
                            std::int32_t status=0;
                            LegacySettings settings;
                            std::uint32_t enabled=0, mode_count=0;
                            char message[256]{};
                        } legacy;
                        legacy.status=response.status;
                        legacy.settings=legacy_settings(configuration.settings);
                        legacy.enabled=configuration.enabled;
                        legacy.mode_count=configuration.modes.size();
                        std::memcpy(legacy.message,response.message,sizeof(legacy.message));
                        iovec parts[2]{{&legacy,sizeof(legacy)},
                            {configuration.modes.data(),configuration.modes.size()*sizeof(StereoMode)}};
                        msghdr message{};message.msg_iov=parts;message.msg_iovlen=2;
                        (void)sendmsg(peer,&message,MSG_NOSIGNAL);
                    }
                    else
                    {
                        response.settings = configuration.settings;
                        response.enabled = configuration.enabled;
                        response.mode_count = configuration.modes.size();
                        iovec parts[2]{{&response, sizeof(response)},
                                      {configuration.modes.data(), configuration.modes.size() * sizeof(StereoMode)}};
                        msghdr message{}; message.msg_iov = parts; message.msg_iovlen = 2;
                        (void)sendmsg(peer, &message, MSG_NOSIGNAL);
                    }
                    close(peer);
                }
                else
                    close(peer);
            }
        }
        if (peers.empty())
            continue;
        auto frame = latest_();
        if (!frame || frame->info.sequence == revision ||
            frame->pixels.size() != frame->info.payload_bytes)
            continue;
        const auto extra =
            frame->gray_pixels.empty() ? 0 : sizeof(StereoGrayInfo) + frame->gray_pixels.size();
        if (frame->info.reserved != extra || frame->pixels.size() > memory_size_ - sizeof(Shared) ||
            extra > memory_size_ - sizeof(Shared) - frame->pixels.size())
            continue;
        auto *h = static_cast<Shared *>(mapping_);
        __atomic_store_n(&h->guard, ++guard, __ATOMIC_SEQ_CST);
        h->info = frame->info;
        std::memcpy(static_cast<char *>(mapping_) + sizeof(Shared), frame->pixels.data(),
                    frame->pixels.size());
        if (extra)
        {
            auto *tail = static_cast<char *>(mapping_) + sizeof(Shared) + frame->pixels.size();
            std::memcpy(tail, &frame->gray, sizeof(frame->gray));
            std::memcpy(tail + sizeof(frame->gray), frame->gray_pixels.data(),
                        frame->gray_pixels.size());
        }
        __atomic_store_n(&h->guard, ++guard, __ATOMIC_RELEASE);
        revision = frame->info.sequence;
    }
    for (int peer : peers)
        close(peer);
    if (demand_.exchange(false))
        (void)lease_(false, lease_dense, lease_diagnostic);
}
StereoConfiguration stereo_configuration(const StereoSettings *desired, const std::string &path)
{
    int fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    try
    {
        auto a = address(path);
        if (fd < 0 || connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)))
            throw std::runtime_error(
                "CAMERA_CONTROL_UNAVAILABLE: cannot connect to capture service");
        ControlRequest request;
        if (desired)
        {
            request.operation = 2;
            request.settings = *desired;
        }
        if (send(fd, &request, sizeof(request), MSG_NOSIGNAL) != sizeof(request))
            throw std::runtime_error(
                "CAMERA_CONTROL_UNAVAILABLE: camera configuration request failed");
        pollfd p{fd, POLLIN, 0};
        int ready;
        do
        {
            ready = poll(&p, 1, 20000);
        } while (ready < 0 && errno == EINTR);
        if (ready <= 0)
            throw std::runtime_error("CAMERA_CONTROL_UNAVAILABLE: camera configuration timed out");
        const auto bytes = recv(fd, nullptr, 0, MSG_PEEK | MSG_TRUNC);
        if (bytes < static_cast<ssize_t>(sizeof(ControlReply)))
            throw std::runtime_error("Invalid stereo configuration reply");
        std::vector<std::uint8_t> packet(static_cast<size_t>(bytes));
        if (recv(fd, packet.data(), packet.size(), MSG_TRUNC) != bytes)
            throw std::runtime_error("Incomplete stereo configuration reply");
        ControlReply response;
        std::memcpy(&response, packet.data(), sizeof(response));
        if (response.magic != stereo_magic || response.version != control_version ||
            response.mode_count != (packet.size() - sizeof(response)) / sizeof(StereoMode) ||
            (packet.size() - sizeof(response)) % sizeof(StereoMode))
            throw std::runtime_error("Invalid stereo configuration layout");
        if (response.status)
            throw std::runtime_error(
                std::string(response.status == -EBUSY ? "CAMERA_BUSY: " : "CAMERA_CONFIG_FAILED: ") +
                std::string(response.message, strnlen(response.message, sizeof(response.message))) +
                " (" + std::to_string(response.status) + ")");
        StereoConfiguration configuration;
        configuration.settings = response.settings;
        configuration.enabled = response.enabled;
        configuration.mode_count = response.mode_count;
        configuration.modes.resize(response.mode_count);
        if (response.mode_count)
            std::memcpy(configuration.modes.data(), packet.data() + sizeof(response),
                        packet.size() - sizeof(response));
        close_fd(fd);
        return configuration;
    }
    catch (...)
    {
        close_fd(fd);
        throw;
    }
}
StereoClient::StereoClient(const std::string &path, bool dense, bool diagnostic)
{
    try
    {
        minimum_timestamp_ = monotonic_ns();
        socket_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
        auto a = address(path);
        if (socket_ < 0 || connect(socket_, reinterpret_cast<sockaddr *>(&a), sizeof(a)))
            throw std::runtime_error("Cannot connect to rectified stereo IPC: " + path);
        std::uint32_t hello[3]{stereo_magic, stereo_version, diagnostic ? 2u : dense ? 1u : 0u};
        if (send(socket_, hello, sizeof(hello), MSG_NOSIGNAL) != sizeof(hello))
            throw std::runtime_error("Stereo IPC handshake write failed");
        pollfd p{socket_, POLLIN, 0};
        if (poll(&p, 1, 20000) <= 0)
            throw std::runtime_error("Stereo IPC initialization timed out");
        Reply r{};
        iovec io{&r, sizeof(r)};
        alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
        msghdr msg{};
        msg.msg_iov = &io;
        msg.msg_iovlen = 1;
        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        if (recvmsg(socket_, &msg, MSG_CMSG_CLOEXEC) != sizeof(r) || r.bytes < sizeof(Shared) ||
            (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)))
            throw std::runtime_error("Invalid stereo IPC reply");
        if (r.status)
            throw std::runtime_error(std::string(r.message, strnlen(r.message, sizeof(r.message))));
        auto *c = CMSG_FIRSTHDR(&msg);
        if (!c || c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_RIGHTS ||
            c->cmsg_len != CMSG_LEN(sizeof(int)))
            throw std::runtime_error("Missing stereo memory descriptor");
        std::memcpy(&memory_, CMSG_DATA(c), sizeof(int));
        struct stat status{};
        if (fstat(memory_, &status) || status.st_size < 0 ||
            static_cast<std::uint64_t>(status.st_size) != r.bytes)
            throw std::runtime_error("Stereo shared memory size differs from publisher reply");
        memory_size_ = r.bytes;
        mapping_ = mmap(nullptr, memory_size_, PROT_READ, MAP_SHARED, memory_, 0);
        if (mapping_ == MAP_FAILED)
        {
            mapping_ = nullptr;
            throw std::runtime_error("Cannot map rectified stereo frames");
        }
    }
    catch (...)
    {
        if (mapping_)
            munmap(mapping_, memory_size_);
        close_fd(memory_);
        close_fd(socket_);
        throw;
    }
}
StereoClient::~StereoClient()
{
    if (mapping_)
        munmap(mapping_, memory_size_);
    close_fd(memory_);
    close_fd(socket_);
}
void StereoClient::setDense(bool dense)
{
    const std::uint32_t request[3]{stereo_magic, stereo_version, dense ? 1u : 0u};
    if (send(socket_, request, sizeof(request), MSG_NOSIGNAL) != sizeof(request))
        throw std::runtime_error("CAMERA_CONFIG_FAILED: cannot change depth demand");
    pollfd p{socket_, POLLIN, 0};
    Reply response{};
    if (poll(&p, 1, 20000) <= 0 ||
        recv(socket_, &response, sizeof(response), MSG_TRUNC) != sizeof(response))
        throw std::runtime_error("CAMERA_CONFIG_FAILED: depth demand update timed out");
    if (response.status)
        throw std::runtime_error("CAMERA_CONFIG_FAILED: depth demand update rejected (" +
                                 std::to_string(response.status) + ")");
}
bool StereoClient::read(StereoFrame &frame)
{
    pollfd p{socket_, 0, 0};
    if (poll(&p, 1, 0) > 0 && (p.revents & (POLLHUP | POLLERR | POLLNVAL)))
        throw std::runtime_error("Rectified stereo publisher disconnected");
    auto *h = static_cast<const Shared *>(mapping_);
    for (int retry = 0; retry < 4; ++retry)
    {
        const auto before = __atomic_load_n(&h->guard, __ATOMIC_ACQUIRE);
        if (!before || (before & 1))
            return false;
        const auto info = h->info;
        const auto pixels = std::uint64_t(info.width) * info.height;
        if (info.magic != stereo_magic || info.version != stereo_version || info.projection > 1 ||
            !info.width || !info.height ||
            pixels > info.payload_bytes / 6 ||
            (info.payload_bytes != pixels * 10 && info.payload_bytes != pixels * 6) ||
            std::uint64_t(info.payload_bytes) + info.reserved > memory_size_ - sizeof(Shared))
        {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (before != __atomic_load_n(&h->guard, __ATOMIC_ACQUIRE))
                continue;
            throw std::runtime_error("Invalid rectified stereo metadata");
        }
        if (info.sequence == cursor_ || info.timestamp_ns < minimum_timestamp_)
            return false;
        StereoGrayInfo gray{};
        bool valid_gray = true;
        if (info.reserved)
        {
            if (info.reserved < sizeof(gray))
                valid_gray = false;
            else
            {
                std::memcpy(&gray,
                            static_cast<const char *>(mapping_) + sizeof(Shared) +
                                info.payload_bytes,
                            sizeof(gray));
                valid_gray =
                    gray.magic == 0x59475243 && gray.version == 1 && gray.width && gray.height &&
                    (info.reserved - sizeof(gray)) % 2 == 0 &&
                    std::uint64_t(gray.width) * gray.height == (info.reserved - sizeof(gray)) / 2 &&
                    gray.fx > 0 && gray.fy > 0;
            }
        }
        if (!valid_gray)
        {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (before != __atomic_load_n(&h->guard, __ATOMIC_ACQUIRE))
                continue;
            throw std::runtime_error("Invalid rectified gray stereo metadata");
        }
        frame.info = info;
        frame.pixels.resize(info.payload_bytes);
        std::memcpy(frame.pixels.data(), static_cast<const char *>(mapping_) + sizeof(Shared),
                    info.payload_bytes);
        frame.gray = gray;
        frame.gray_pixels.resize(info.reserved ? info.reserved - sizeof(gray) : 0);
        if (info.reserved)
            std::memcpy(frame.gray_pixels.data(),
                        static_cast<const char *>(mapping_) + sizeof(Shared) + info.payload_bytes +
                            sizeof(gray),
                        frame.gray_pixels.size());
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (before == __atomic_load_n(&h->guard, __ATOMIC_ACQUIRE))
        {
            cursor_ = info.sequence;
            return true;
        }
    }
    return false;
}
} // namespace cambold_ipc
