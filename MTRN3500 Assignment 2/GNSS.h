#pragma once

#include <NetworkedModule.h>

// Define GNSS data parsing struct
// Code apapted from MTRN3500 lecture code
#pragma pack(push, 4)
struct GNSSData
{
    unsigned int Header;        // 4 bytes 0xAA 0x44 0x12 0x1C
    unsigned char Discard1[40];
    double Northing;            //starting byte location: 44
    double Easting;             //starting byte location: 52
    double Height;              //starting byte location: 60
    unsigned char Discard2[40];
    unsigned int CRC;           //starting byte location: 108
};
#pragma pack(pop, 4)

// Definition for CRC check
#define CRC32_POLYNOMIAL 0xEDB88320L

ref class GNSS : public NetworkedModule {
public:
    // Constructor to set up members
    GNSS(SM_ThreadManagement^ SM_TM, SM_GPS^ SM_GPS);

    // Send/Recieve data from shared memory structures
    // Process heartbeat updates
    error_state processSharedMemory() override;

    // Shutdown required modules in the software
    // Note: non-critical thread, only shut down itself
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for GPS
    void threadFunction() override;

    error_state connect(String^ hostName, int portNumber) override;	// Establish TCP connection
    error_state disconnect() override;                              // Quick disconnect of TCP
    
    // Communiation through tcp (data transmit)
    error_state communicate() override;

private:
    // Additional data members or helper functions
    SM_GPS^ SM_GPS_;
    Stopwatch^ GPS_Stopwatch;
    double Northing;
    double Easting;
    double Height;
    unsigned int CRC;
    unsigned int calcCRC;
    // CRC calc helper fn.
    unsigned long CRC32Value(int i);
    unsigned long CalculateBlockCRC32(unsigned long ulCount, unsigned char* ucBuffer);
};