#pragma once

#include <NetworkedModule.h>

ref class Display : public NetworkedModule {
public:
    // Constructor to set up members
    Display(SM_ThreadManagement^ SM_TM, SM_Laser^ SM_lidar, SM_GPS^ SM_GPS);
    
    // Send/Recieve data from shared memory structures
    // Process heartbeat updates
    error_state processSharedMemory() override;

    // Shutdown required modules in the software
    // Note: non-critical thread, only shut down itself
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for TMM
    void threadFunction() override;

    error_state connect(String^ hostName, int portNumber) override;	// Establish TCP connection
    error_state disconnect() override;                              // Quick disconnect of TCP
    
    // Communicate with the Display and runs data check
    error_state communicate() override;

private:
    // Additional data members or helper functions
    Stopwatch^ DIS_Stopwatch;
    SM_Laser^ SM_LASER_;
    SM_GPS^ SM_GPS_;
    array<unsigned char>^ SendData;		// Array to store commands to be send through comms
    double Northing;                    // Local storage for GNSS data
    double Easting;
    double Height;
    array<double>^ x;                   // Local storage for Lidar data
    array<double>^ y;
    array<double>^ negY;
    // MATLAB sepcific communication helper fn.
    void sendDisplayData(array<double>^ xData, array<double>^ yData);
};