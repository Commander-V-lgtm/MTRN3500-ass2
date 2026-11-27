#pragma once

#include <ControllerInterface.h>
#include <UGVModule.h>

ref class Controller : public UGVModule {
public:
    // Constructor to set up members
    Controller(SM_ThreadManagement^ SM_TM, SM_Controller^ SM_CTR);

    // Detructor and finaliser to clear out non-managed heap
    ~Controller();
    !Controller();

    // Send/Recieve data from shared memory structures
    // Process heartbeat updates
    error_state processSharedMemory() override;

    // Shutdown required modules in the software
    // Note: non-critical thread, only shut down itself
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for Controller
    void threadFunction() override;

private:
    // Additional data members or helper function
    SM_ThreadManagement^ SM_TM_;
    SM_Controller^ SM_CTR_;
    ControllerInterface* _CTR_INT;
    controllerState* _CTR_State;
    Stopwatch^ CTR_Stopwatch;
    double CmdSteering;
    double CmdSpeed;
    // helper function to bypass the isConnect anomaly return
    bool connectivity();
};