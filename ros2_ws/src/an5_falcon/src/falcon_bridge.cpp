// Copia del puente que usa Unity (~/drivers/libnifalcon/bridge/falcon_bridge.cpp),
// incluida en an5_falcon para que el nodo ROS 2 maneje el Falcon EXACTAMENTE igual
// (bucle de E/S a 1 kHz, centrado del mango, fuerza con caducidad de 250 ms).
// Cambios respecto al original: cabecera an5_falcon/falcon_bridge.h, <cmath>, y
// liberar el dispositivo si la apertura falla (antes quedaba un FalconDevice
// sin liberar en cada reintento).
#include "an5_falcon/falcon_bridge.h"
#include <cmath>
#include <iostream>
#include <cstring>
#include <memory>
#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <unistd.h>

#include "falcon/core/FalconDevice.h"
#include "falcon/firmware/FalconFirmwareNovintSDK.h"
#include "falcon/grip/FalconGripFourButton.h"
#include "falcon/kinematic/FalconKinematicStamper.h"
#include "falcon/util/FalconFirmwareBinaryNvent.h"

using namespace libnifalcon;

static FalconDevice* g_device = nullptr;
static std::atomic<bool> g_ready(false);
static std::atomic<bool> g_threadRunning(false);
static std::thread g_ioThread;
static std::mutex g_stateMutex;
static double g_pos[3] = {0.0, 0.0, 0.0};
static double g_force[3] = {0.0, 0.0, 0.0};
static unsigned int g_buttonMask = 0;
static std::chrono::steady_clock::time_point g_lastForceUpdate;

static bool g_centerHoldEnabled = false;
static double g_center[3] = {0.0, 0.0, 0.11};
static double g_centerStiffness = 80.0;
static double g_centerDamping = 4.0;
static double g_centerMaxForce = 6.0;
static double g_centerGravityComp = 0.0;
static double g_filteredVelocity[3] = {0.0, 0.0, 0.0};
static bool g_hasPrevPos = false;
static std::chrono::steady_clock::time_point g_lastPosTime;

static double clamp_force(double value)
{
    const double maxForce = 15.0;
    if (!(value == value)) return 0.0;
    if (value > maxForce) return maxForce;
    if (value < -maxForce) return -maxForce;
    return value;
}

static double clamp_nonnegative(double value, double maxValue)
{
    if (!(value == value) || value < 0.0) return 0.0;
    if (value > maxValue) return maxValue;
    return value;
}

static double finite_or_zero(double value)
{
    return (value == value) ? value : 0.0;
}

static void io_thread_main()
{
    while (g_threadRunning.load())
    {
        std::array<double, 3> externalForce = {0.0, 0.0, 0.0};
        std::array<double, 3> centerTarget = {0.0, 0.0, 0.0};
        double centerK = 0.0, centerD = 0.0, centerMax = 0.0, gravityComp = 0.0;
        double posSnapshot[3] = {0.0, 0.0, 0.0};
        bool centerEnabled = false;
        long long positionAgeMs = 0;

        {
            std::lock_guard<std::mutex> lock(g_stateMutex);
            auto now = std::chrono::steady_clock::now();
            long long forceAgeMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - g_lastForceUpdate).count();
            if (forceAgeMs > 250)
            {
                g_force[0] = g_force[1] = g_force[2] = 0.0;
            }

            positionAgeMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - g_lastPosTime).count();
            if (positionAgeMs > 250)
            {
                g_filteredVelocity[0] = g_filteredVelocity[1] = g_filteredVelocity[2] = 0.0;
            }

            externalForce = { g_force[0], g_force[1], g_force[2] };
            centerTarget = { g_center[0], g_center[1], g_center[2] };
            centerK = g_centerStiffness;
            centerD = g_centerDamping;
            centerMax = g_centerMaxForce;
            gravityComp = g_centerGravityComp;
            centerEnabled = g_centerHoldEnabled && positionAgeMs <= 250;
            posSnapshot[0] = g_pos[0]; posSnapshot[1] = g_pos[1]; posSnapshot[2] = g_pos[2];
        }

        if (!g_device) break;

        std::array<double, 3> holdForce = {0.0, 0.0, 0.0};
        if (centerEnabled)
        {
            for (int i = 0; i < 3; ++i)
            {
                holdForce[i] = centerK * (centerTarget[i] - posSnapshot[i]) - centerD * g_filteredVelocity[i];
            }
            holdForce[2] += gravityComp;

            double holdMagnitude = std::sqrt(
                holdForce[0] * holdForce[0] +
                holdForce[1] * holdForce[1] +
                holdForce[2] * holdForce[2]);
            if (holdMagnitude > centerMax && holdMagnitude > 1e-9)
            {
                double scale = centerMax / holdMagnitude;
                holdForce[0] *= scale; holdForce[1] *= scale; holdForce[2] *= scale;
            }
        }

        std::array<double, 3> force;
        for (int i = 0; i < 3; ++i)
        {
            force[i] = clamp_force(externalForce[i] + holdForce[i]);
        }

        try
        {
            g_device->setForce(force);
            if (g_device->runIOLoop())
            {
                std::array<double, 3> newPos = g_device->getPosition();
                auto now = std::chrono::steady_clock::now();
                double dt = std::chrono::duration_cast<std::chrono::duration<double>>(
                    now - g_lastPosTime).count();
                if (g_hasPrevPos && dt > 0.0001 && dt < 0.1)
                {
                    for (int i = 0; i < 3; ++i)
                    {
                        double instant = (newPos[i] - posSnapshot[i]) / dt;
                        if (instant > 1.0) instant = 1.0;
                        else if (instant < -1.0) instant = -1.0;
                        g_filteredVelocity[i] = 0.85 * g_filteredVelocity[i] + 0.15 * instant;
                        if (g_filteredVelocity[i] > 1.0) g_filteredVelocity[i] = 1.0;
                        else if (g_filteredVelocity[i] < -1.0) g_filteredVelocity[i] = -1.0;
                    }
                }
                else
                {
                    g_filteredVelocity[0] = g_filteredVelocity[1] = g_filteredVelocity[2] = 0.0;
                }
                g_hasPrevPos = true;
                g_lastPosTime = now;

                auto grip = g_device->getFalconGrip();
                unsigned int mask = grip ? (grip->getDigitalInputs() & 0x0F) : 0;
                std::lock_guard<std::mutex> lock(g_stateMutex);
                g_pos[0] = newPos[0]; g_pos[1] = newPos[1]; g_pos[2] = newPos[2];
                g_buttonMask = mask;
            }
        }
        catch (...) {}

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

extern "C" {

bool falcon_init()
{
    if (g_ready.load() && g_device) {
        return true;
    }
    
    try {
        g_device = new FalconDevice();
        g_device->setFalconFirmware<FalconFirmwareNovintSDK>();
        g_device->setFalconGrip<FalconGripFourButton>();
        g_device->setFalconKinematic<FalconKinematicStamper>();
        
        if (!g_device->open(0)) {
            for (int i = 1; i < 5; i++) {
                if (g_device->open(i)) break;
            }
            if (!g_device->isOpen()) {
                delete g_device;
                g_device = nullptr;
                return false;
            }
        }
        
        bool firmware_loaded = false;
        for (int i = 0; i < 10 && !firmware_loaded; ++i) {
            if (!g_device->getFalconFirmware()->loadFirmware(true, NOVINT_FALCON_NVENT_FIRMWARE_SIZE, const_cast<uint8_t*>(NOVINT_FALCON_NVENT_FIRMWARE))) {
                g_device->close();
                usleep(300000);
                for (int idx = 0; idx < 5; idx++) if (g_device->open(idx)) break;
                usleep(200000);
            } else {
                firmware_loaded = true;
                break;
            }
        }
        if (!firmware_loaded) {
            try { g_device->close(); } catch (...) {}
            delete g_device;
            g_device = nullptr;
            return false;
        }
        
        // Calibración como el CLI
        g_device->getFalconFirmware()->setHomingMode(true);
        for (int i = 0; i < 2000; i++) {
            g_device->runIOLoop();
            if (g_device->getFalconFirmware()->isHomed()) {
                break;
            }
            usleep(5000);
        }
        g_device->getFalconFirmware()->setHomingMode(false);
        std::array<double, 3> initialPos = g_device->getPosition();
        auto initialTime = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(g_stateMutex);
            g_force[0] = g_force[1] = g_force[2] = 0.0;
            g_centerHoldEnabled = false;
            g_lastForceUpdate = initialTime;
            g_pos[0] = initialPos[0]; g_pos[1] = initialPos[1]; g_pos[2] = initialPos[2];
        }
        g_filteredVelocity[0] = g_filteredVelocity[1] = g_filteredVelocity[2] = 0.0;
        g_lastPosTime = initialTime;
        g_hasPrevPos = true;
        g_threadRunning.store(true);
        g_ioThread = std::thread(io_thread_main);
        g_ready.store(true);
        std::cout << "[FALCON_BRIDGE] Falcon inicializado con fuerza a 1 kHz" << std::endl;
        return true;
    } catch (const std::exception& e) {
        g_threadRunning.store(false);
        if (g_ioThread.joinable()) g_ioThread.join();
        if (g_device) {
            try { g_device->close(); } catch (...) {}
            delete g_device;
            g_device = nullptr;
        }
        g_ready.store(false);
        std::cerr << "[FALCON_BRIDGE] Excepcion: " << e.what() << std::endl;
        return false;
    }
}

void falcon_set_force(double x, double y, double z)
{
    std::lock_guard<std::mutex> lock(g_stateMutex);
    g_force[0] = clamp_force(x);
    g_force[1] = clamp_force(y);
    g_force[2] = clamp_force(z);
    g_lastForceUpdate = std::chrono::steady_clock::now();
}

void falcon_set_center_hold(int enabled, double x, double y, double z,
                            double stiffness, double damping,
                            double maxForce, double gravityCompN)
{
    std::lock_guard<std::mutex> lock(g_stateMutex);
    g_centerHoldEnabled = enabled != 0;
    g_center[0] = finite_or_zero(x);
    g_center[1] = finite_or_zero(y);
    g_center[2] = finite_or_zero(z);
    g_centerStiffness = clamp_nonnegative(stiffness, 1000.0);
    g_centerDamping = clamp_nonnegative(damping, 100.0);
    g_centerMaxForce = clamp_nonnegative(maxForce, 15.0);
    g_centerGravityComp = clamp_force(gravityCompN);
}

void falcon_update()
{
}

void falcon_get_pos(double* x, double* y, double* z) {
    std::lock_guard<std::mutex> lock(g_stateMutex);
    if (x) *x = g_pos[0]; if (y) *y = g_pos[1]; if (z) *z = g_pos[2];
}
unsigned int falcon_get_button_mask() {
    std::lock_guard<std::mutex> lock(g_stateMutex);
    return g_buttonMask;
}
bool falcon_is_ready() { return g_ready.load() && g_device != nullptr; }
void falcon_shutdown() {
    g_threadRunning.store(false);
    if (g_ioThread.joinable()) g_ioThread.join();

    if (g_device) {
        try {
            std::array<double, 3> zero = { 0.0, 0.0, 0.0 };
            g_device->setForce(zero);
            g_device->runIOLoop();
            g_device->close();
        } catch (...) {}
        delete g_device;
        g_device = nullptr;
    }
    g_ready.store(false);
    std::lock_guard<std::mutex> lock(g_stateMutex);
    g_centerHoldEnabled = false;
    g_pos[0]=g_pos[1]=g_pos[2]=0;
    g_force[0]=g_force[1]=g_force[2]=0;
    g_buttonMask=0;
}

} // extern "C"
