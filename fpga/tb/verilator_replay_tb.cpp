// Native Verilator 5.020 C++ replay-injection harness for zvezda_avionics.
//
// Used by `make -C fpga sim-verilator` because cocotb 2.1 requires a newer
// VerilatedVpi API (`clearEvalNeeded`) than Ubuntu 24.04's Verilator 5.020.
//
// Input file format: repeated [u32_be len][len raw CCSDS TC bytes].
// Drives each TC packet onto `uart_rx_i` (8N1), waits for the FPGA to finish
// transmitting its `uart_tx_o` response, and writes every raw captured TM byte
// to the output file for byte-exact comparison against golden.avionics & Icarus.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "Vzvezda_avionics.h"
#include "verilated.h"

#ifndef SIM_CLK_HZ
#define SIM_CLK_HZ 12000000
#endif
#ifndef SIM_BAUD
#define SIM_BAUD 1000000
#endif

static constexpr int BIT_CYCLES = (SIM_CLK_HZ + SIM_BAUD / 2) / SIM_BAUD;

struct UartRxDecoder {
    int state = 0;  // 0=idle, 1=start, 2=data, 3=stop
    int cnt = 0;
    int bitn = 0;
    uint8_t shift = 0;
    int idle_cycles = 0;
    std::vector<uint8_t> bytes;

    void step(int tx_line) {
        if (state == 0) {
            if (tx_line == 0) {
                state = 1;
                cnt = 0;
                idle_cycles = 0;
            } else {
                idle_cycles++;
            }
        } else if (state == 1) {
            idle_cycles = 0;
            if (cnt == BIT_CYCLES / 2 - 1) {
                cnt = 0;
                bitn = 0;
                state = (tx_line == 0) ? 2 : 0;
            } else {
                cnt++;
            }
        } else if (state == 2) {
            idle_cycles = 0;
            if (cnt == BIT_CYCLES - 1) {
                cnt = 0;
                shift = static_cast<uint8_t>((shift >> 1) | ((tx_line & 1) << 7));
                if (bitn == 7) {
                    state = 3;
                } else {
                    bitn++;
                }
            } else {
                cnt++;
            }
        } else {
            idle_cycles = 0;
            if (cnt == BIT_CYCLES - 1) {
                cnt = 0;
                state = 0;
                if (tx_line == 1) {
                    bytes.push_back(shift);
                }
            } else {
                cnt++;
            }
        }
    }
};

static uint64_t g_cycles = 0;

static void tick(Vzvezda_avionics& dut, UartRxDecoder& rx) {
    dut.clk = 1;
    dut.eval();
    rx.step(dut.uart_tx_o);
    dut.clk = 0;
    dut.eval();
    g_cycles++;
}

static void send_uart_byte(Vzvezda_avionics& dut, UartRxDecoder& rx, uint8_t b) {
    // start bit
    dut.uart_rx_i = 0;
    for (int i = 0; i < BIT_CYCLES; ++i) tick(dut, rx);
    // 8 data bits LSB first
    for (int bit = 0; bit < 8; ++bit) {
        dut.uart_rx_i = (b >> bit) & 1;
        for (int i = 0; i < BIT_CYCLES; ++i) tick(dut, rx);
    }
    // stop bit
    dut.uart_rx_i = 1;
    for (int i = 0; i < BIT_CYCLES; ++i) tick(dut, rx);
}

static std::vector<std::vector<uint8_t>> read_tc_stream(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        std::cerr << "ERROR: cannot open TC input file: " << path << "\n";
        std::exit(2);
    }
    std::vector<std::vector<uint8_t>> pkts;
    while (true) {
        uint8_t hdr[4];
        if (!ifs.read(reinterpret_cast<char*>(hdr), 4)) {
            break;
        }
        uint32_t len = (uint32_t(hdr[0]) << 24) | (uint32_t(hdr[1]) << 16) |
                       (uint32_t(hdr[2]) << 8) | uint32_t(hdr[3]);
        std::vector<uint8_t> pkt(len);
        if (len > 0 && !ifs.read(reinterpret_cast<char*>(pkt.data()), len)) {
            std::cerr << "ERROR: truncated TC packet in " << path << "\n";
            std::exit(2);
        }
        pkts.push_back(std::move(pkt));
    }
    return pkts;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <tc_packets.bin> <tm_out.bin>\n";
        return 2;
    }
    const std::string in_path = argv[1];
    const std::string out_path = argv[2];
    auto pkts = read_tc_stream(in_path);

    Vzvezda_avionics dut;
    UartRxDecoder rx;

    dut.rst = 1;
    dut.uart_rx_i = 1;
    dut.arm_switch_i = 1;
    dut.sonar_echo_i = 0;
    dut.i2c_sda_i = 1;
    dut.clk = 0;
    dut.eval();
    for (int i = 0; i < 6; ++i) tick(dut, rx);
    dut.rst = 0;
    // Wait for ccsds_framer 128-cycle seq_mem clear
    for (int i = 0; i < 140; ++i) tick(dut, rx);

    const int settle_idle = 25 * BIT_CYCLES;  // 2.5 byte times quiet after last TX byte
    for (const auto& pkt : pkts) {
        for (uint8_t b : pkt) {
            send_uart_byte(dut, rx, b);
        }
        // Wait until TX finishes responding (either after new bytes settle or idle timeout)
        int min_wait = 30 * BIT_CYCLES;
        int waited = 0;
        while (waited < min_wait || rx.idle_cycles < settle_idle) {
            tick(dut, rx);
            waited++;
            if (waited > 2000 * BIT_CYCLES) break;
        }
    }
    // Extra drain window for trailing PROBE chunks if any
    int tail = 0;
    while (rx.idle_cycles < 40 * BIT_CYCLES && tail < 4000 * BIT_CYCLES) {
        tick(dut, rx);
        tail++;
    }

    std::ofstream ofs(out_path, std::ios::binary);
    if (!ofs) {
        std::cerr << "ERROR: cannot open TM output file: " << out_path << "\n";
        return 2;
    }
    ofs.write(reinterpret_cast<const char*>(rx.bytes.data()),
              static_cast<std::streamsize>(rx.bytes.size()));
    ofs.close();

    std::cout << "Verilator replay done: cycles=" << g_cycles
              << " tc_pkts=" << pkts.size()
              << " tm_bytes=" << rx.bytes.size()
              << " mode=" << int(dut.dbg_mode)
              << " heater_gate=" << int(dut.dbg_heater_gate)
              << " tmr_mm_cnt=" << int(dut.dbg_tmr_mismatch_count)
              << " dup_mm_cnt=" << int(dut.dbg_dup_mismatch_count)
              << " inject_mode=" << int(dut.dbg_inject_mode)
              << "\n";
    return 0;
}
