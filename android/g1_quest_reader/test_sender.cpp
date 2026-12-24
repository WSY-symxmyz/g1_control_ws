// Host-side synthetic headset. Uses the exact APK link code. Build with
// g++ -std=c++17 -Iapp/src -Ithird_party/monocypher test_sender.cpp monocypher.o -pthread
// Args: key_hex port seconds [peer]. Reads "sample" control lines on stdin:
//   grip_l grip_r trigger buttons lz_offset head_yaw flags_override(-1) generation
//   [left_forward right_forward right_up [left_inward [right_inward]]]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <sstream>

#include "g1_link.hpp"

int main(int argc, char** argv) {
    if (argc < 4) return 2;
    uint8_t key[32];
    for (int i = 0; i < 32; ++i) key[i] = uint8_t(strtoul(std::string(argv[1] + 2 * i, 2).c_str(), nullptr, 16));
    g1::Link link;
    std::vector<std::string> peers;
    if (argc > 4) peers.push_back(argv[4]);
    if (!link.start(key, peers, uint16_t(atoi(argv[2])), [](const char* s) { fprintf(stderr, "%s\n", s); })) return 3;
    std::mutex m;
    float gl = 0, gr = 0, trig = 0, dy = 0, yaw = 0, lf = 0, rf = 0, ru = 0, inward = 0, rin = 0;
    unsigned buttons = 0, generation = 1;
    long flags = -1;
    std::thread input([&] {
        for (std::string line; std::getline(std::cin, line);) {
            std::istringstream in(line);
            std::lock_guard<std::mutex> lock(m);
            in >> gl >> gr >> trig >> buttons >> dy >> yaw >> flags >> generation;
            if (!(in >> lf >> rf >> ru)) lf = rf = ru = 0;
            if (!(in >> inward)) inward = 0;
            if (!(in >> rin)) rin = 0;
        }
    });
    input.detach();
    const int64_t end = g1::now_ns() + int64_t(atof(argv[3]) * 1e9);
    unsigned stops = 0;
    bool held = false;
    while (g1::now_ns() < end) {
        g1::Sample s;
        {
            std::lock_guard<std::mutex> lock(m);
            s.sample_ns = g1::now_ns();
            s.predicted_ns = s.sample_ns + 30000000;
            s.flags = flags >= 0 ? uint32_t(flags) : 255u;
            s.buttons = buttons;
            s.space_generation = generation;
            if ((buttons & g1::A) && !held) ++stops;
            held = buttons & g1::A;
            s.stop_count = stops;
            s.head = {{0, 1.6f, 0}, {0, std::sin(yaw / 2), 0, std::cos(yaw / 2)}};
            s.left = {{-.2f + inward, 1.1f + dy, -.35f - lf}, {0, 0, 0, 1}};
            s.right = {{.2f - rin, 1.1f + ru, -.35f - rf}, {0, 0, 0, 1}};
            s.lhand = {{0, 0}, trig, gl};
            s.rhand = {{0, 0}, 0, gr};
        }
        link.submit(s);
        static uint32_t seen = 0;
        if (link.haptic_status() != seen) {
            seen = link.haptic_status();
            printf("haptic %u %u %u\n", seen >> 16, seen >> 8 & 255, seen & 3);
            fflush(stdout);
        }
        usleep(13889);
    }
    link.stop();
    return 0;
}
