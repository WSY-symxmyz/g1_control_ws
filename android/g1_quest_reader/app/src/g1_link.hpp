// G1 Quest link v1. Authenticated UDP from the headset to one trusted PC.
// Portable C++17. The APK and the host interoperability test share this file.
// All integers and floats are little-endian. Layout is mirrored in quest_link.py.
#pragma once
#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "monocypher.h"

namespace g1 {

constexpr uint16_t kPort = 47110;
enum Type : uint8_t { HELLO = 1, WELCOME = 2, POSE = 3, ECHO = 4 };
enum Flag : uint32_t {
    FOCUSED = 1, STAGE = 2, HEAD_VALID = 4, HEAD_TRACKED = 8,
    LEFT_VALID = 16, LEFT_TRACKED = 32, RIGHT_VALID = 64, RIGHT_TRACKED = 128
};
enum Button : uint32_t { A = 1, B = 2, X = 4, Y = 8, MENU = 16, LSTICK = 32, RSTICK = 64 };

#pragma pack(push, 1)
struct Header {            // Doubles as the unique 24-byte AEAD nonce.
    char magic[4] = {'G', '1', 'Q', 'L'};
    uint8_t version = 1;
    uint8_t type = 0;
    uint16_t reserved = 0;
    uint64_t session = 0;
    uint64_t seq = 0;
};
struct Pose { float p[3]; float q[4]; };   // metres, quaternion xyzw
struct Hand { float stick[2]; float trigger; float grip; };
struct Sample {
    int64_t sample_ns = 0;       // CLOCK_MONOTONIC when poses were queried
    int64_t predicted_ns = 0;    // XrTime the poses are predicted for
    int64_t send_ns = 0;         // CLOCK_MONOTONIC at send
    int64_t echo[4] = {};        // t1 headset send, t2 PC receive, t3 PC send, t4 headset receive
    uint32_t space_generation = 0;
    uint32_t stop_count = 0;     // Latched count of stop presses
    uint32_t flags = 0;
    uint32_t buttons = 0;
    Pose head{}, left{}, right{};
    Hand lhand{}, rhand{};
};
struct Echo { uint64_t seq; int64_t t1, t2, t3; uint32_t status; };
struct Hello { Header h; uint8_t cn[16]; uint8_t mac[16]; };
struct Welcome { Header h; uint8_t cn[16]; uint8_t sn[16]; uint8_t mac[16]; };
#pragma pack(pop)
static_assert(sizeof(Header) == 24 && sizeof(Sample) == 188 && sizeof(Echo) == 36);

inline int64_t now_ns() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return int64_t(t.tv_sec) * 1000000000 + t.tv_nsec;
}

inline bool random_bytes(void* p, size_t n) {
    return getrandom(p, n, 0) == ssize_t(n);
}

class Link {
public:
    using Log = void (*)(const char*);

    // key: 32-byte pairing secret. peers: optional fixed PC addresses.
    bool start(const uint8_t key[32], std::vector<std::string> peers, uint16_t port, Log log) {
        if (running) return true;
        memcpy(psk, key, 32);
        log_ = log;
        port_ = port;
        manual.clear();
        for (auto& s : peers) {
            in_addr a{};
            if (inet_pton(AF_INET, s.c_str(), &a) == 1) manual.push_back(a.s_addr);
        }
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return false;
        int one = 1, tos = 0xB8;
        setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &one, sizeof one);
        setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof tos);
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
        running = true;
        worker = std::thread([this] { run(); });
        return true;
    }

    void stop() {
        if (!running) return;
        running = false;
        worker.join();
        std::lock_guard<std::mutex> lock(m);
        close(fd);
        fd = -1;
        connected = false;
        crypto_wipe(psk, sizeof psk);
        crypto_wipe(tx, sizeof tx);
        crypto_wipe(rx, sizeof rx);
    }

    // Send one fresh sample at once. An unfocused sample is repeated by the worker.
    // Failed or blocked sends are dropped. Old poses are never queued.
    void submit(const Sample& s) {
        std::lock_guard<std::mutex> lock(m);
        last = s;
        send_locked();
    }

    bool is_connected() const { return connected; }
    uint64_t send_errors() const { return errors; }
    // Latest haptic event: count << 16 | kind << 8 | hands.
    uint32_t haptic_status() const { return status; }

private:
    void send_locked() {
        if (!connected || fd < 0) return;
        uint8_t packet[sizeof(Header) + 16 + sizeof(Sample)];
        Header h;
        h.type = POSE;
        h.session = session;
        h.seq = ++seq;
        memcpy(last.echo, echo, sizeof echo);
        last.send_ns = now_ns();
        memcpy(packet, &h, sizeof h);
        crypto_aead_lock(packet + 40, packet + 24, tx, packet, packet, 24,
                         reinterpret_cast<const uint8_t*>(&last), sizeof last);
        if (sendto(fd, packet, sizeof packet, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer),
                   sizeof peer) != ssize_t(sizeof packet)) ++errors;
        last_send = last.send_ns;
    }

    void hello() {
        Hello p{};
        p.h.type = HELLO;
        p.h.session = hello_id;
        p.h.seq = ++hello_seq;
        memcpy(p.cn, cn, 16);
        crypto_blake2b_keyed(p.mac, 16, psk, 32, reinterpret_cast<uint8_t*>(&p), sizeof p - 16);
        std::vector<uint32_t> to = manual;
        to.push_back(htonl(INADDR_BROADCAST));
        ifaddrs* list = nullptr;
        if (getifaddrs(&list) == 0) {
            for (auto* i = list; i; i = i->ifa_next)
                if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && i->ifa_broadaddr &&
                    (i->ifa_flags & IFF_BROADCAST) && (i->ifa_flags & IFF_UP))
                    to.push_back(reinterpret_cast<sockaddr_in*>(i->ifa_broadaddr)->sin_addr.s_addr);
            freeifaddrs(list);
        }
        for (auto a : to) {
            sockaddr_in d{};
            d.sin_family = AF_INET;
            d.sin_port = htons(port_);
            d.sin_addr.s_addr = a;
            sendto(fd, &p, sizeof p, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&d), sizeof d);
        }
    }

    void receive() {
        uint8_t b[256];
        sockaddr_in from{};
        socklen_t len = sizeof from;
        ssize_t n;
        while ((n = recvfrom(fd, b, sizeof b, 0, reinterpret_cast<sockaddr*>(&from), &len)) > 0) {
            const int64_t t4 = now_ns();
            Header h;
            const Header expected;
            if (n < ssize_t(sizeof h)) continue;
            memcpy(&h, b, sizeof h);
            if (memcmp(h.magic, expected.magic, 4) || h.version != 1) continue;
            if (h.type == WELCOME && n == sizeof(Welcome)) {
                Welcome w;
                memcpy(&w, b, sizeof w);
                uint8_t mac[16];
                crypto_blake2b_keyed(mac, 16, psk, 32, b, sizeof w - 16);
                if (crypto_verify16(mac, w.mac) || crypto_verify16(w.cn, cn) || h.seq != hello_id) continue;
                uint8_t info[11 + 40], keys[64];
                memcpy(info, "g1-quest-v1", 11);
                memcpy(info + 11, cn, 16);
                memcpy(info + 27, w.sn, 16);
                memcpy(info + 43, &h.session, 8);
                crypto_blake2b_keyed(keys, 64, psk, 32, info, sizeof info);
                std::lock_guard<std::mutex> lock(m);
                memcpy(tx, keys, 32);
                memcpy(rx, keys + 32, 32);
                crypto_wipe(keys, sizeof keys);
                session = h.session;
                seq = echo_seq = 0;
                memset(echo, 0, sizeof echo);
                peer = from;
                connected = true;
                last_echo = t4;
                random_bytes(cn, 16);          // A welcome is accepted once.
                if (log_) log_("PC connected");
            } else if (h.type == ECHO && n == 40 + ssize_t(sizeof(Echo))) {
                std::lock_guard<std::mutex> lock(m);
                Echo e;
                if (!connected || h.session != session || h.seq <= echo_seq ||
                    crypto_aead_unlock(reinterpret_cast<uint8_t*>(&e), b + 24, rx, b, b, 24,
                                       b + 40, sizeof e)) continue;
                echo_seq = h.seq;
                last_echo = t4;
                status = e.status;
                echo[0] = e.t1; echo[1] = e.t2; echo[2] = e.t3; echo[3] = t4;
            }
        }
    }

    void run() {
        random_bytes(&hello_id, 8);
        random_bytes(cn, 16);
        int64_t last_hello = 0;
        while (running) {
            pollfd p{fd, POLLIN, 0};
            poll(&p, 1, 20);
            if (p.revents & POLLIN) receive();
            const int64_t now = now_ns();
            std::lock_guard<std::mutex> lock(m);
            if ((!connected || now - last_echo > 1000000000) && now - last_hello > 300000000) {
                hello();
                last_hello = now;
            }
            if (connected && now - last_echo > 5000000000) {
                connected = false;
                if (log_) log_("PC lost, searching");
            }
            // Repeat a stopped state. Never repeat a usable pose.
            if (connected && !(last.flags & FOCUSED) && now - last_send > 100000000) send_locked();
        }
    }

    std::mutex m;
    std::thread worker;
    std::atomic<bool> running{false}, connected{false};
    std::atomic<uint64_t> errors{0};
    std::atomic<uint32_t> status{0};
    std::vector<uint32_t> manual;
    Log log_ = nullptr;
    int fd = -1;
    uint16_t port_ = kPort;
    sockaddr_in peer{};
    Sample last{};
    uint8_t psk[32]{}, tx[32]{}, rx[32]{}, cn[16]{};
    uint64_t hello_id = 0, hello_seq = 0, session = 0, seq = 0, echo_seq = 0;
    int64_t echo[4]{}, last_echo = 0, last_send = 0;
};

}  // namespace g1
