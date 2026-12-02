// language: C, file: pcan_basic_send.c, target: Windows x64 + PEAK PCAN-Basic SDK
//
// Minimal J1939 genset ECU sender: EEC1 / EEC2 / ET1 / DM1 at 1500 rpm, 50 % load.
// Build: add PCANBasic.lib to the linker, keep PCANBasic.dll next to the .exe.
//   cl pcan_basic_send.c PCANBasic.lib
// Same PGNs and encodings as the Python simulator; use this when the bench has
// no Python and you want the smallest possible footprint.

#include <windows.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include "PCANBasic.h"

#define SA_ENGINE 0x00

static int clamp_i(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static int enc(double value, double scale, double offset, int bits) {
    int raw = (int)lround((value - offset) / scale);
    return clamp_i(raw, 0, (1 << bits) - 1);
}

static uint32_t jid(int prio, int pgn, int sa) {
    int edp = (pgn >> 17) & 1, dp = (pgn >> 16) & 1;
    int pf = (pgn >> 8) & 0xFF, ps = pgn & 0xFF;
    return ((uint32_t)(prio & 7) << 26) | ((uint32_t)edp << 25) |
           ((uint32_t)dp << 24) | ((uint32_t)pf << 16) |
           ((uint32_t)ps << 8) | (uint32_t)(sa & 0xFF);
}

static void build_eec1(uint8_t *d, double rpm, double tq, double demand,
                       int starter, int torque_mode) {
    int rpmraw = enc(rpm, 0.125, 0.0, 16);
    d[0] = (uint8_t)(0xF0 | (torque_mode & 0x0F));   /* EEC1 data[0] */
    d[1] = (uint8_t)enc(demand, 1.0, -125.0, 8);     /* SPN 512 */
    d[2] = (uint8_t)enc(tq, 1.0, -125.0, 8);         /* SPN 513 */
    d[3] = (uint8_t)(rpmraw & 0xFF);                 /* SPN 190 data[3..4] */
    d[4] = (uint8_t)((rpmraw >> 8) & 0xFF);
    d[5] = SA_ENGINE;
    d[6] = (uint8_t)(0xF0 | (starter & 0x0F));
    d[7] = (uint8_t)enc(demand, 1.0, -125.0, 8);     /* SPN 2432 */
}

static void build_eec2(uint8_t *d, double load) {
    d[0] = 0x00;
    d[1] = 0x00;                                     /* SPN 91 pedal */
    d[2] = (uint8_t)enc(load, 1.0, 0.0, 8);          /* SPN 92 load */
    d[3] = 0x00;                                     /* SPN 974 remote pedal */
    d[4] = 0xFF; d[5] = 0xFF; d[6] = 0xFF; d[7] = 0xFF;
}

static void build_et1(uint8_t *d, double coolant, double oil_c, double oil_press) {
    int oil = enc(oil_c, 0.03125, -273.0, 16);
    int turbo = enc(90.0, 0.03125, -273.0, 16);
    d[0] = (uint8_t)enc(coolant, 1.0, -40.0, 8);
    d[1] = (uint8_t)enc(30.0, 1.0, -40.0, 8);
    d[2] = (uint8_t)(oil & 0xFF);
    d[3] = (uint8_t)((oil >> 8) & 0xFF);
    d[4] = (uint8_t)(turbo & 0xFF);
    d[5] = (uint8_t)((turbo >> 8) & 0xFF);
    d[6] = (uint8_t)enc(35.0, 1.0, -40.0, 8);
    d[7] = (uint8_t)enc(oil_press, 4.0, 0.0, 8);
}

static void build_dm1(uint8_t *d) {
    d[0] = 0x00; d[1] = 0x00;
    d[2] = 0xFF; d[3] = 0xFF; d[4] = 0xFF; d[5] = 0xFF; d[6] = 0xFF; d[7] = 0xFF;
}

static int send_pgn(TPCANHandle ch, int prio, int pgn, const uint8_t *data) {
    TPCANMsg m;
    memset(&m, 0, sizeof(m));
    m.ID = jid(prio, pgn, SA_ENGINE);
    m.MSGTYPE = PCAN_MESSAGE_EXTENDED;
    m.LEN = 8;
    memcpy(m.DATA, data, 8);
    TPCANStatus st = CAN_Write(ch, &m);
    if (st != PCAN_ERROR_OK) {
        char buf[256];
        CAN_GetErrorText(st, 0, buf);
        fprintf(stderr, "CAN_Write pgn %d failed: %s\n", pgn, buf);
        return 0;
    }
    return 1;
}

int main(void) {
    TPCANHandle ch = PCAN_USBBUS1;
    TPCANStatus st = CAN_Initialize(ch, PCAN_BAUD_250K, 0, 0, 0);
    if (st != PCAN_ERROR_OK) {
        char buf[256];
        CAN_GetErrorText(st, 0, buf);
        fprintf(stderr, "CAN_Initialize failed: %s\n", buf);
        return 1;
    }

    printf("genset ECU -> PCAN_USBBUS1 @ 250k, 1500 rpm, 50%% load (Ctrl+C to stop)\n");

    uint8_t eec1[8], eec2[8], et1[8], dm1[8];
    build_eec2(eec2, 50.0);
    build_et1(et1, 82.0, 96.0, 420.0);
    build_dm1(dm1);

    for (int tick = 0;; tick++) {
        build_eec1(eec1, 1500.0, 47.0, 50.0, 0, 9);
        if (!send_pgn(ch, 3, 61444, eec1)) break;      // EEC1 50 ms
        if (!send_pgn(ch, 3, 61443, eec2)) break;      // EEC2 50 ms
        if (tick % 20 == 0) {                          // ET1 / DM1 1 s
            if (!send_pgn(ch, 3, 65262, et1)) break;
            if (!send_pgn(ch, 6, 65226, dm1)) break;
        }
        Sleep(50);
    }

    CAN_Uninitialize(ch);
    return 0;
}
