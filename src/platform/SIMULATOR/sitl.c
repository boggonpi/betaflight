/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
 #include <unistd.h>
#include <errno.h>
#include <time.h>

#include "common/maths.h"

#include "build/debug.h"

#include "drivers/adc_impl.h"
#include "drivers/io.h"
#include "drivers/dma.h"
#include "drivers/motor_impl.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/pwm_output.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/light_led.h"

#include "drivers/timer.h"
#include "timer_def.h"

#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/barometer/barometer_virtual.h"
#include "flight/imu.h"

#include "config/feature.h"
#include "config/config.h"
#include "config/config_streamer.h"
#include "config/config_streamer_impl.h"
#include "config/config_eeprom_impl.h"

#include "scheduler/scheduler.h"

#include "pg/rx.h"
#include "pg/motor.h"

#include "rx/rx.h"
#include "rx/spektrum.h"

#include "io/gps.h"
#include "io/gps_virtual.h"

#include "dyad.h"
#include "udplink.h"
#include <SDL.h>
#include "jsmn.h"

void joystick_rc_update(void);
int joystick_rc_init(void);

uint32_t SystemCoreClock;

typedef struct servo_packet_16 {
    uint16_t magic;         // 18458 expected magic value
    uint16_t frame_rate;
    uint32_t frame_count;
    uint16_t pwm[16];
} servo_packet_16;

static fdm_packet fdmPkt;
// static rc_packet rcPkt;
static servo_packet_16 pwmPkt;
static servo_packet_raw pwmRawPkt;

jsmn_parser p;
// jsmntok_t json_tokens[64]; /* We expect no more than 64 JSON tokens */


static bool rc_received = false;
static bool fdm_received = false;

static struct timespec start_time;
static double simRate = 1.0;
static pthread_t tcpWorker, udpWorker, sdlWorkerRC;
static bool workerRunning = true;
// static udpLink_t stateLink, pwmLink, pwmRawLink, rcLink;
static udpLink_t pwmLink;
static pthread_mutex_t updateLock;
static pthread_mutex_t mainLoopLock;
static char simulator_ip[32] = "127.0.0.1";

#define PORT_PWM_RAW    9001    // Out
#define PORT_PWM        9002    // Out
#define PORT_STATE      9003    // In
#define PORT_RC         9004    // In

int targetParseArgs(int argc, char * argv[])
{
    //The first argument should be target IP.
    if (argc > 1) {
        strcpy(simulator_ip, argv[1]);
    }

    printf("[SITL] The SITL will output to IP %s:%d (Gazebo) and %s:%d (RealFlightBridge)\n",
           simulator_ip, PORT_PWM, simulator_ip, PORT_PWM_RAW);
    return 0;
}

int timeval_sub(struct timespec *result, struct timespec *x, struct timespec *y);

int lockMainPID(void)
{
    return pthread_mutex_trylock(&mainLoopLock);
}

#define RAD2DEG (180.0 / M_PI)
#define ACC_SCALE (256 / 9.80665)
#define GYRO_SCALE (16.4)

static void sendMotorUpdate(void)
{
    //udpSend(&pwmLink, &pwmPkt, sizeof(servo_packet_16));
}

static void updateState(const fdm_packet* pkt)
{
    // printf("Update state\n");
    static double last_timestamp = 0; // in seconds
    static uint64_t last_realtime = 0; // in uS
    static struct timespec last_ts; // last packet

    struct timespec now_ts;
    clock_gettime(CLOCK_MONOTONIC, &now_ts);

    const uint64_t realtime_now = micros64_real();
    if (realtime_now > last_realtime + 500*1e3) { // 500ms timeout
        last_timestamp = pkt->timestamp;
        last_realtime = realtime_now;
        printf("Update state returning early\n");
        sendMotorUpdate();
        // pthread_mutex_unlock(&updateLock);
        return;
    }

    const double deltaSim = pkt->timestamp - last_timestamp;  // in seconds
    if (deltaSim < 0) { // don't use old packet
        return;
    }

    int16_t x,y,z;
    x = constrain(-pkt->imu_linear_acceleration_xyz[0] * ACC_SCALE, -32767, 32767);
    y = constrain(-pkt->imu_linear_acceleration_xyz[1] * ACC_SCALE, -32767, 32767);
    z = constrain(-pkt->imu_linear_acceleration_xyz[2] * ACC_SCALE, -32767, 32767);
    virtualAccSet(virtualAccDev, x, y, z);
//    printf("[acc]%lf,%lf,%lf\n", pkt->imu_linear_acceleration_xyz[0], pkt->imu_linear_acceleration_xyz[1], pkt->imu_linear_acceleration_xyz[2]);

    x = constrain(pkt->imu_angular_velocity_rpy[0] * GYRO_SCALE * RAD2DEG, -32767, 32767);
    y = constrain(-pkt->imu_angular_velocity_rpy[1] * GYRO_SCALE * RAD2DEG, -32767, 32767);
    z = constrain(-pkt->imu_angular_velocity_rpy[2] * GYRO_SCALE * RAD2DEG, -32767, 32767);
    virtualGyroSet(virtualGyroDev, x, y, z);
    // printf("[gyr]%lf,%lf,%lf\n", pkt->imu_angular_velocity_rpy[0], pkt->imu_angular_velocity_rpy[1], pkt->imu_angular_velocity_rpy[2]);

    // temperature in 0.01 C = 25 deg
    //virtualBaroSet(pkt->pressure, 2500);
#if !defined(USE_IMU_CALC)
#if defined(SET_IMU_FROM_EULER)
    // set from Euler
    double qw = pkt->imu_orientation_quat[0];
    double qx = pkt->imu_orientation_quat[1];
    double qy = pkt->imu_orientation_quat[2];
    double qz = pkt->imu_orientation_quat[3];
    double ysqr = qy * qy;
    double xf, yf, zf;

    // roll (x-axis rotation)
    double t0 = +2.0 * (qw * qx + qy * qz);
    double t1 = +1.0 - 2.0 * (qx * qx + ysqr);
    xf = atan2(t0, t1) * RAD2DEG;

    // pitch (y-axis rotation)
    double t2 = +2.0 * (qw * qy - qz * qx);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    yf = asin(t2) * RAD2DEG; // from wiki

    // yaw (z-axis rotation)
    double t3 = +2.0 * (qw * qz + qx * qy);
    double t4 = +1.0 - 2.0 * (ysqr + qz * qz);
    zf = atan2(t3, t4) * RAD2DEG;
    imuSetAttitudeRPY(xf, -yf, zf); // yes! pitch was inverted!!
#else
    imuSetAttitudeQuat(pkt->imu_orientation_quat[0], pkt->imu_orientation_quat[1], pkt->imu_orientation_quat[2], pkt->imu_orientation_quat[3]);
#endif
#endif

#if defined(USE_VIRTUAL_GPS)
    const double longitude = pkt->position_xyz[0];
    const double latitude = pkt->position_xyz[1];
    const double altitude = pkt->position_xyz[2];
    const double speed = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]));
    const double speed3D = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]) + sq(pkt->velocity_xyz[2]));
    double course = atan2(pkt->velocity_xyz[0], pkt->velocity_xyz[1]) * RAD2DEG;
    if (course < 0.0) {
        course += 360.0;
    }
    setVirtualGPS(latitude, longitude, altitude, speed, speed3D, course);
#endif

#if defined(SIMULATOR_IMU_SYNC)
    imuSetHasNewData(deltaSim*1e6);
    imuUpdateAttitude(micros());
#endif

    if (deltaSim < 0.02 && deltaSim > 0) { // simulator should run faster than 50Hz
//        simRate = simRate * 0.5 + (1e6 * deltaSim / (realtime_now - last_realtime)) * 0.5;
        struct timespec out_ts;
        timeval_sub(&out_ts, &now_ts, &last_ts);
        simRate = deltaSim / (out_ts.tv_sec + 1e-9*out_ts.tv_nsec);
    }
//    printf("simRate = %lf, millis64 = %lu, millis64_real = %lu, deltaSim = %lf\n", simRate, millis64(), millis64_real(), deltaSim*1e6);

    last_timestamp = pkt->timestamp;
    last_realtime = micros64_real();

    last_ts.tv_sec = now_ts.tv_sec;
    last_ts.tv_nsec = now_ts.tv_nsec;

    pthread_mutex_unlock(&updateLock); // can send PWM output now

#if defined(SIMULATOR_GYROPID_SYNC)
    pthread_mutex_unlock(&mainLoopLock); // can run main loop
#endif
}

const char *kick = "\x1a\x48\xe9\x03\xbb\x2c\x00\x00\xe8\x03\xe8\x03\xe8\x03\xe8\x03\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00";


static int parse_json(char *s, fdm_packet *fdmPkt)
{
    jsmntok_t json_tokens[64] = {};
    jsmn_init(&p);
    int r = jsmn_parse(&p, s, strlen(s), json_tokens, 64); // "s" is the char array holding the json content

    fdmPkt->timestamp = strtod(&s[json_tokens[2].start], NULL);
    fdmPkt->imu_angular_velocity_rpy[0] = strtod(&s[json_tokens[7].start], NULL);
    fdmPkt->imu_angular_velocity_rpy[1] = strtod(&s[json_tokens[8].start], NULL);
    fdmPkt->imu_angular_velocity_rpy[2] = strtod(&s[json_tokens[9].start], NULL);
    fdmPkt->imu_linear_acceleration_xyz[0] = strtod(&s[json_tokens[12].start], NULL);
    fdmPkt->imu_linear_acceleration_xyz[1] = strtod(&s[json_tokens[13].start], NULL);
    fdmPkt->imu_linear_acceleration_xyz[2] = strtod(&s[json_tokens[14].start], NULL);
    fdmPkt->position_xyz[0] = strtod(&s[json_tokens[17].start], NULL);
    fdmPkt->position_xyz[1] = strtod(&s[json_tokens[18].start], NULL);
    fdmPkt->position_xyz[2] = strtod(&s[json_tokens[19].start], NULL);
    fdmPkt->imu_orientation_quat[0] = strtod(&s[json_tokens[22].start], NULL);
    fdmPkt->imu_orientation_quat[1] = strtod(&s[json_tokens[23].start], NULL);
    fdmPkt->imu_orientation_quat[2] = strtod(&s[json_tokens[24].start], NULL);
    fdmPkt->imu_orientation_quat[3] = strtod(&s[json_tokens[25].start], NULL);
    fdmPkt->velocity_xyz[0] = strtod(&s[json_tokens[28].start], NULL);
    fdmPkt->velocity_xyz[1] = strtod(&s[json_tokens[29].start], NULL);
    fdmPkt->velocity_xyz[2] = strtod(&s[json_tokens[30].start], NULL);
    return r;
}
//echo -ne '\x1a\x48\xe9\x03\xbb\x2c\x00\x00\xe8\x03\xe8\x03\xe8\x03\xe8\x03\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00' | nc -u localhost 9002
static void* udpThread(void* data)
{
    UNUSED(data);
    int n = 0;

    while (workerRunning) {
        char jsonpkt[512] = {0};
        memset(jsonpkt, 0, sizeof(jsonpkt));
        // n = udpRecv(&pwmLink, &fdmPkt, sizeof(fdm_packet), 100);
        n = udpRecv(&pwmLink, &jsonpkt, sizeof(jsonpkt), 100);
        UNUSED(n);
        printf("%s\n", jsonpkt);
        parse_json(jsonpkt, &fdmPkt);
        printf(
        "n=%d "
        "timestamp=%f "
        "imu_angular_velocity_rpy[3]=%f,%f,%f " // rad/s -> range: +/- 8192; +/- 2000 deg/se
        "imu_linear_acceleration_xyz[3]=%f,%f,%f "    // m/s/s NED, body frame -> sim 1G = 9.80665, FC 1G = 256
        "imu_orientation_quat[4]=%f,%f,%f,%f "     //w, x, y, z
        "velocity_xyz[3]=%f,%f,%f "             // m/s, earth frame
        "position_xyz[3]=%f,%f,%f\n\n ",             // meters, NED from origin
        n,fdmPkt.timestamp,
        fdmPkt.imu_angular_velocity_rpy[0], fdmPkt.imu_angular_velocity_rpy[1], fdmPkt.imu_angular_velocity_rpy[2],
        fdmPkt.imu_linear_acceleration_xyz[0], fdmPkt.imu_linear_acceleration_xyz[1], fdmPkt.imu_linear_acceleration_xyz[2],
        fdmPkt.imu_orientation_quat[0], fdmPkt.imu_orientation_quat[1], fdmPkt.imu_orientation_quat[2], fdmPkt.imu_orientation_quat[3],
        fdmPkt.velocity_xyz[0], fdmPkt.velocity_xyz[1], fdmPkt.velocity_xyz[2],
        fdmPkt.position_xyz[0], fdmPkt.position_xyz[1], fdmPkt.position_xyz[2]
        );
        // printf("received timestap%f %d\n", n);
        // if (n == -1) {

        if ((n > 400 && n < 600)) {
            if (!fdm_received) {
                // udpSend(&pwmLink, kick, 40);
                printf("[SITL] new fdm\n");// %d t:%f from %s:%d\n", n, fdmPkt.timestamp, inet_ntoa(stateLink.recv.sin_addr), stateLink.recv.sin_port);
                fdm_received = true;
            }
            updateState(&fdmPkt);
        }
    }

    printf("udpThread end!!\n");
    return NULL;
}
struct Command {
    float roll; // -1.0 to 1.0
    float pitch; // -1.0 to 1.0
    float yaw; // -1.0 to 1.0
    float thrust; // 0.0 to 1.0
    float armed; // disable outputs if false
};
extern struct Command command;

float readRCSITL(const rxRuntimeState_t *rxRuntimeState, uint8_t channel)
{
    // printf("Read RC\n");
    UNUSED(rxRuntimeState);
    switch (channel) {
        case 0:
            // return 1500.0f
            return command.roll;
        case 1:
            // return 1500.0f
            return command.pitch;
        case 2:
            // return 1600.0f
            return command.thrust;
        case 3:
            // return 1500.0f
            return command.yaw;
        case 4:
            return command.armed;
                // return 1600.0f;
            // else
            //     return 1000.0f;
        default:
            return 0;
    }
}

uint8_t rxRCFrameStatus(rxRuntimeState_t *rxRuntimeState)
{
    // printf("Read RC frame status\n");
    UNUSED(rxRuntimeState);
    return RX_FRAME_COMPLETE;
}

// static void *udpRCThread(void *data)
// {
//     UNUSED(data);
//     int n = 0;

//     while (workerRunning) {
//         n = udpRecv(&rcLink, &rcPkt, sizeof(rc_packet), 100);
//         if (n == sizeof(rc_packet)) {
//             if (!rc_received) {
//                 printf("[SITL] new rc %d: t:%f AETR: %d %d %d %d AUX1-4: %d %d %d %d\n", n, rcPkt.timestamp,
//                     rcPkt.channels[0], rcPkt.channels[1],rcPkt.channels[2],rcPkt.channels[3],
//                     rcPkt.channels[4], rcPkt.channels[5],rcPkt.channels[6],rcPkt.channels[7]);

//                 rxRuntimeState.channelCount = SIMULATOR_MAX_RC_CHANNELS;
//                 rxRuntimeState.rcReadRawFn = readRCSITL;
//                 rxRuntimeState.rcFrameStatusFn = rxRCFrameStatus;

//                 rxRuntimeState.rxProvider = RX_PROVIDER_UDP;
//                 rc_received = true;
//             }
//         }
//     }

//     printf("udpRCThread end!!\n");
//     return NULL;
// }

static void *sdlRCThread(void *data)
{
    UNUSED(data);
    // int n = 0;

    while (workerRunning) {
        // n = udpRecv(&rcLink, &rcPkt, sizeof(rc_packet), 100);
        joystick_rc_update();
        // printf("rc: roll/pitch/throttle/yaw/arm=%f %f %f %f %f!!\n", (double)command.roll, (double)command.pitch, (double)command.thrust, (double)command.yaw, (double)command.armed);
        // sleep(1);
        // if (!rc_received) {


            // printf("[SITL] new rc %d: t:%f AETR: %d %d %d %d AUX1-4: %d %d %d %d\n", n, rcPkt.timestamp,
            //     rcPkt.channels[0], rcPkt.channels[1],rcPkt.channels[2],rcPkt.channels[3],
            //     rcPkt.channels[4], rcPkt.channels[5],rcPkt.channels[6],rcPkt.channels[7]);

            rxRuntimeState.channelCount = SIMULATOR_MAX_RC_CHANNELS;
            rxRuntimeState.rcReadRawFn = readRCSITL;
            rxRuntimeState.rcFrameStatusFn = rxRCFrameStatus;

            rxRuntimeState.rxProvider = RX_PROVIDER_UDP;
            rc_received = true;
        // }
        // printf("sdlRCThread going3!!\n");

    }

    printf("sdlRCThread end!!\n");
    return NULL;
}

// static void* tcpThread(void* data)
// {
//     UNUSED(data);

//     dyad_init();
//     dyad_setTickInterval(0.2f);
//     dyad_setUpdateTimeout(0.01f);

//     while (workerRunning) {
//         dyad_update();
//     }

//     dyad_shutdown();
//     printf("tcpThread end!!\n");
//     return NULL;
// }

// system
void systemInit(void)
{
    int ret = 0;
    joystick_rc_init();
    clock_gettime(CLOCK_MONOTONIC, &start_time);
    printf("[system]Init...\n");

    SystemCoreClock = 500 * 1e6; // virtual 500MHz

    if (pthread_mutex_init(&updateLock, NULL) != 0) {
        printf("Create updateLock error!\n");
        exit(1);
    }

    if (pthread_mutex_init(&mainLoopLock, NULL) != 0) {
        printf("Create mainLoopLock error!\n");
        exit(1);
    }

    // ret = pthread_create(&tcpWorker, NULL, tcpThread, NULL);
    // if (ret != 0) {
    //     printf("Create tcpWorker error!\n");
    //     exit(1);
    // }

    ret = udpInit(&pwmLink, simulator_ip, PORT_PWM, false);
    printf("[SITL] init PwmOut UDP link to gazebo %s:%d...%d\n", simulator_ip, PORT_PWM, ret);

    // ret = udpInit(&pwmRawLink, simulator_ip, PORT_PWM_RAW, false);
    // printf("[SITL] init PwmOut UDP link to RF9 %s:%d...%d\n", simulator_ip, PORT_PWM_RAW, ret);

    // ret = udpInit(&stateLink, NULL, PORT_STATE, true);
    // printf("[SITL] start UDP server @%d...%d\n", PORT_STATE, ret);

    // ret = udpInit(&rcLink, NULL, PORT_RC, true);
    // printf("[SITL] start UDP server for RC input @%d...%d\n", PORT_RC, ret);

    ret = pthread_create(&udpWorker, NULL, udpThread, NULL);
    if (ret != 0) {
        printf("Create udpWorker error!\n");
        exit(1);
    }
    // printf("%p\n", udpThread);
    // printf("%p\n", sdlRCThread);
    printf("%p", udpThread);
    printf("%p", sdlRCThread);
    printf("%p", &udpWorker);
    printf("%p", &tcpWorker);
    printf("%p", &sdlWorkerRC);
    ret = pthread_create(&sdlWorkerRC, NULL, sdlRCThread, NULL);
    if (ret != 0) {
        printf("Create udpRCThread error!\n");
        exit(1);
    }
    virtualBaroSet(101325, 2500);
}

void systemReset(void)
{
    printf("[system]Reset!\n");
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    pthread_join(udpWorker, NULL);
    pthread_join(sdlWorkerRC, NULL);
    exit(0);
}
void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);

    printf("[system]ResetToBootloader!\n");
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    pthread_join(udpWorker, NULL);
    pthread_join(sdlWorkerRC, NULL);
    exit(0);
}

void timerInit(void)
{
    printf("[timer]Init...\n");
}

void failureMode(failureMode_e mode)
{
    printf("[failureMode]!!! %d\n", mode);
    while (1);
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("Failure LED flash for: [failureMode]!!! %d\n", mode);
}

// Time part
// Thanks ArduPilot
uint64_t nanos64_real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec*1e9 + ts.tv_nsec) - (start_time.tv_sec*1e9 + start_time.tv_nsec);
}

uint64_t micros64_real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e6*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t millis64_real(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e3*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t micros64(void)
{
    static uint64_t last = 0;
    static uint64_t out = 0;
    uint64_t now = nanos64_real();

    out += (now - last) * simRate;
    last = now;

    return out*1e-3;
//    return micros64_real();
}

uint64_t millis64(void)
{
    static uint64_t last = 0;
    static uint64_t out = 0;
    uint64_t now = nanos64_real();

    out += (now - last) * simRate;
    last = now;

    return out*1e-6;
//    return millis64_real();
}

uint32_t micros(void)
{
    return micros64() & 0xFFFFFFFF;
}

uint32_t millis(void)
{
    return millis64() & 0xFFFFFFFF;
}

int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return clockCycles;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}

uint32_t getCycleCounter(void)
{
    return (uint32_t) (micros64() & 0xFFFFFFFF);
}

static void microsleep(uint32_t usec)
{
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = usec*1000UL;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) ;
}

void delayMicroseconds(uint32_t us)
{
    microsleep(us / simRate);
}

void delayMicroseconds_real(uint32_t us)
{
    microsleep(us);
}

void delay(uint32_t ms)
{
    uint64_t start = millis64();

    while ((millis64() - start) < ms) {
        microsleep(1000);
    }
}

// Subtract the ‘struct timespec’ values X and Y,  storing the result in RESULT.
// Return 1 if the difference is negative, otherwise 0.
// result = x - y
// from: http://www.gnu.org/software/libc/manual/html_node/Elapsed-Time.html
int timeval_sub(struct timespec *result, struct timespec *x, struct timespec *y)
{
    unsigned int s_carry = 0;
    unsigned int ns_carry = 0;
    // Perform the carry for the later subtraction by updating y.
    if (x->tv_nsec < y->tv_nsec) {
        int nsec = (y->tv_nsec - x->tv_nsec) / 1000000000 + 1;
        ns_carry += 1000000000 * nsec;
        s_carry += nsec;
    }

    // Compute the time remaining to wait. tv_usec is certainly positive.
    result->tv_sec = x->tv_sec - y->tv_sec - s_carry;
    result->tv_nsec = x->tv_nsec - y->tv_nsec + ns_carry;

    // Return 1 if result is negative.
    return x->tv_sec < y->tv_sec;
}

// PWM part
<<<<<<< HEAD
=======
pwmOutputPort_t motors[];
>>>>>>> 8311a5b44 (Implement SDL joystick.)
static pwmOutputPort_t servos[MAX_SUPPORTED_SERVOS];

// real value to send
static int16_t motorsPwm[MAX_SUPPORTED_MOTORS];
static int16_t servosPwm[MAX_SUPPORTED_SERVOS];
static int16_t idlePulse;

void servoDevInit(const servoDevConfig_t *servoConfig)
{
    printf("[SITL] Init servos num %d rate %d center %d\n", MAX_SUPPORTED_SERVOS,
           servoConfig->servoPwmRate, servoConfig->servoCenterPulse);
    for (uint8_t servoIndex = 0; servoIndex < MAX_SUPPORTED_SERVOS; servoIndex++) {
        servos[servoIndex].enabled = true;
    }
}

pwmOutputPort_t *pwmGetMotors(void)
{
    return pwmMotors;
}

static float pwmConvertFromExternal(uint16_t externalValue)
{
    return (float)externalValue;
}

static uint16_t pwmConvertToExternal(float motorValue)
{
    return (uint16_t)motorValue;
}

static void pwmDisableMotors(void)
{
    // NOOP
}

static void pwmWriteMotor(uint8_t index, float value)
{
    if (pthread_mutex_trylock(&updateLock) != 0) return;

    if (index < MAX_SUPPORTED_MOTORS) {
        motorsPwm[index] = value - idlePulse;
    }

    if (index < pwmRawPkt.motorCount) {
        pwmRawPkt.pwm_output_raw[index] = value;
    }

    pthread_mutex_unlock(&updateLock); // can send PWM output now
}

static void pwmWriteMotorInt(uint8_t index, uint16_t value)
{
    pwmWriteMotor(index, (float)value);
}

static void pwmShutdownPulsesForAllMotors(void)
{
    // NOOP
}

static void pwmCompleteMotorUpdate(void)
{
    // send to simulator
    // for gazebo8 ArduCopterPlugin remap, normal range = [0.0, 1.0], 3D rang = [-1.0, 1.0]

    double outScale = 1000.0;
    if (featureIsEnabled(FEATURE_3D)) {
        outScale = 500.0;
    }
    UNUSED(outScale);

    static uint32_t framec = 1;
    pwmPkt.magic = 18458;         // 18458 expected magic value
    pwmPkt.frame_rate = 1;

    pwmPkt.pwm[3] = motorsPwm[0];
    pwmPkt.pwm[0] = motorsPwm[1];
    pwmPkt.pwm[1] = motorsPwm[2];
    pwmPkt.pwm[2] = motorsPwm[3];
    // pwmPkt.pwm[0] = 1800;
    // pwmPkt.pwm[1] = 1800;
    // pwmPkt.pwm[2] = 1800;
    // pwmPkt.pwm[3] = 1800;
    // pwmPkt.motor_speed[3] = motorsPwm[0] / outScale;
    // pwmPkt.motor_speed[0] = motorsPwm[1] / outScale;
    // pwmPkt.motor_speed[1] = motorsPwm[2] / outScale;
    // pwmPkt.motor_speed[2] = motorsPwm[3] / outScale;

    // get one "fdm_packet" can only send one "servo_packet"!!
    if (pthread_mutex_trylock(&updateLock) != 0)
    {
        // printf("no lock!! Motor update complete\n");
        return;
    }
    pwmPkt.frame_count = framec++;
    udpSend(&pwmLink, &pwmPkt, sizeof(servo_packet_16));
    // printf("Motor update complete frame_count:%u motors:%u/%u/%u/%u\n", pwmPkt.frame_count, pwmPkt.pwm[0], pwmPkt.pwm[1], pwmPkt.pwm[2],pwmPkt.pwm[3]);

//    printf("[pwm]%u:%u,%u,%u,%u\n", idlePulse, motorsPwm[0], motorsPwm[1], motorsPwm[2], motorsPwm[3]);
    // udpSend(&pwmRawLink, &pwmRawPkt, sizeof(servo_packet_raw));
}

void pwmWriteServo(uint8_t index, float value)
{
    servosPwm[index] = value;
    if (index + pwmRawPkt.motorCount < SIMULATOR_MAX_PWM_CHANNELS) {
        // In pwmRawPkt, we put servo right after the motors.
        pwmRawPkt.pwm_output_raw[index + pwmRawPkt.motorCount] = value;
    }
}

static const motorVTable_t vTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = pwmConvertFromExternal,
    .convertMotorToExternal = pwmConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = pwmWriteMotor,
    .writeInt = pwmWriteMotorInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig, uint16_t _idlePulse)
{
    UNUSED(motorConfig);

<<<<<<< HEAD
    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    device->vTable = &vTable;
    
    printf("Initialized motor count %d\n", pwmMotorCount);
    pwmRawPkt.motorCount = pwmMotorCount;
=======
    printf("Initialized motor count %d\n", motorCount);

    pwmRawPkt.motorCount = motorCount;
>>>>>>> 8311a5b44 (Implement SDL joystick.)

    UNUSED(_idlePulse);
    // idlePulse = _idlePulse;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    return true;
}

// ADC part
uint16_t adcGetChannel(uint8_t channel)
{
    UNUSED(channel);
    return 0;
}

// stack part
char _estack;
char _Min_Stack_Size;

// virtual EEPROM
static FILE *eepromFd = NULL;

bool loadEEPROMFromFile(void)
{
    if (eepromFd != NULL) {
        fprintf(stderr, "[FLASH_Unlock] eepromFd != NULL\n");
        return false;
    }

    // open or create
    eepromFd = fopen(EEPROM_FILENAME, "r+");
    if (eepromFd != NULL) {
        // obtain file size:
        fseek(eepromFd, 0, SEEK_END);
        size_t lSize = ftell(eepromFd);
        rewind(eepromFd);

        size_t n = fread(eepromData, 1, sizeof(eepromData), eepromFd);
        if (n == lSize) {
            printf("[FLASH_Unlock] loaded '%s', size = %ld / %ld\n", EEPROM_FILENAME, lSize, sizeof(eepromData));
        } else {
            fprintf(stderr, "[FLASH_Unlock] failed to load '%s'\n", EEPROM_FILENAME);
            return false;
        }
    } else {
        printf("[FLASH_Unlock] created '%s', size = %ld\n", EEPROM_FILENAME, sizeof(eepromData));
        if ((eepromFd = fopen(EEPROM_FILENAME, "w+")) == NULL) {
            fprintf(stderr, "[FLASH_Unlock] failed to create '%s'\n", EEPROM_FILENAME);
            return false;
        }

        if (fwrite(eepromData, sizeof(eepromData), 1, eepromFd) != 1) {
            fprintf(stderr, "[FLASH_Unlock] write failed: %s\n", strerror(errno));
            return false;
        }
    }
    return true;
}

void configUnlock(void)
{
    loadEEPROMFromFile();
}

void configLock(void)
{
    // flush & close
    if (eepromFd != NULL) {
        fseek(eepromFd, 0, SEEK_SET);
        fwrite(eepromData, 1, sizeof(eepromData), eepromFd);
        fclose(eepromFd);
        eepromFd = NULL;
        printf("[FLASH_Lock] saved '%s'\n", EEPROM_FILENAME);
    } else {
        fprintf(stderr, "[FLASH_Lock] eeprom is not unlocked\n");
    }
}

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    STATIC_ASSERT(CONFIG_STREAMER_BUFFER_SIZE == sizeof(uint32_t), "CONFIG_STREAMER_BUFFER_SIZE does not match written size");

    if ((address >= (uintptr_t)eepromData) && (address + sizeof(uint32_t) <= (uintptr_t)ARRAYEND(eepromData))) {
        memcpy((void*)address, buffer, sizeof(config_streamer_buffer_type_t));
        printf("[FLASH_ProgramWord]%p = %08x\n", (void*)address, *((uint32_t*)address));
    } else {
        printf("[FLASH_ProgramWord]%p out of range!\n", (void*)address);
    }
    return CONFIG_RESULT_SUCCESS;
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
    printf("IOConfigGPIO\n");
}

void spektrumBind(rxConfig_t *rxConfig)
{
    UNUSED(rxConfig);
    printf("spektrumBind\n");
}

void debugInit(void)
{
    printf("debugInit\n");
}

void unusedPinsInit(void)
{
    printf("unusedPinsInit\n");
}

void IOHi(IO_t io)
{
    UNUSED(io);
}

void IOLo(IO_t io)
{
    UNUSED(io);
}

void IOInitGlobal(void)
{
    // NOOP
}

IO_t IOGetByTag(ioTag_t tag)
{
    UNUSED(tag);
    return NULL;
}

const mcuTypeInfo_t *getMcuTypeInfo(void)
{
    static const mcuTypeInfo_t info = { .id = MCU_TYPE_SIMULATOR, .name = "SIMULATOR" };
    return &info;
}
