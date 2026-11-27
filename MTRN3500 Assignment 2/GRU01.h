#pragma once

#include <NetworkedModule.h>

// namespace used under parsing (number localisation def)
using namespace System::Globalization;

ref class GRU01 : public NetworkedModule {
public:
    // Constructor to set up members
    GRU01(SM_ThreadManagement^ SM_TM, SM_GR^ SM_GR);

    // Send/Recieve data from shared memory structures
    // Also process heartbeat updates
    error_state processSharedMemory() override;

    // Shutdown required modules in the software
    // Note: for non-critical thread, only shut down itself
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for GNSS - GRU01
    void threadFunction() override;

    error_state connect(String^ hostName, int portNumber) override;	// Establish TCP connection
    error_state disconnect() override;                              // Quick disconnect of TCP

    // Communiation through tcp (data transmit)
    error_state communicate() override;

private:
    // Data members
    SM_GR^ SM_GR_;
    Stopwatch^ GR_Stopwatch;
    String^ GRU01data;
    double Northing;
    double Easting;
    double Altitude;
    unsigned int Validity;
    // Helper fn for parsing degree and minute
    double parseCoordinate(String^ coord);
};