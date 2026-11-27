#pragma once

#include <UGVModule.h>

// Definition of command
#define SLOW_COMMAND 1
#define STOP_COMMAND 2
#define NULL_COMMAND 0

// Number safeguard
#define MIN_VALID_X 10

// Definitions of the vehcile dimensions and thresholds
constexpr int UGVWidth = 250;
constexpr int UGVLength = 500;
constexpr int critOffset = 100;
constexpr int slowThreshold = 2000;
constexpr int stopThreshold = 1000;
constexpr int critThreshold = 500;
constexpr float slowSpeed = 0.5;
constexpr float turnLimit = 15.0;

ref class CrashAvoidance : public UGVModule {
public:
    // Constructor to set up members
    CrashAvoidance(SM_ThreadManagement^ SM_TM, SM_Controller^ SM_CTR, SM_Laser^ SM_LiDAR, SM_VehicleControl^ SM_VC);

    // Send/Recieve data from shared memory structures
    // Process heartbeat updates
    error_state processSharedMemory() override;

    // Shutdown all modules in the software
    // Note: for non-critical thread, only shut down itself
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for CA
    void threadFunction() override;

private:
    // Additional data members or helper functions
    SM_Controller^ SM_CTR_;
    SM_Laser^ SM_LiDAR_;
    SM_VehicleControl^ SM_VC_;
    Stopwatch^ CA_Stopwatch;
    double Speed = 0;
    double Steering = 0;
    double CmdSpeed;
    double CmdSteering;
    int Command = 0;
    array<double>^ RangeX;
    array<double>^ RangeY;
    // Helper fn for the calculation of obstocal avoidance
    // Critical calc (infront cricital threhold)
    bool criticalCalc();
    // Straign line path calc (set command 0 for no obstical; 1 for slow; 2 for stop)
    bool straightCalc();
    // Curved line calc (set command 0 for no obstical; 1 for slow; 2 for stop)
    bool curveCalc();
};