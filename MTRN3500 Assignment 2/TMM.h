#pragma once

#include <UGVModule.h>

// ThreadProperty for all thread used in management
ref struct ThreadProperties
{
	ThreadStart^ ThreadStart_;
	bool Critical;
    uint16_t CrashLimit;
	String^ ThreadName;
	uint8_t BitID;

	ThreadProperties(ThreadStart^ start, uint16_t crash_limit, uint8_t bit_id, String^ threadname)
	{
		ThreadStart_ = start;
		Critical = bit_id & CRITICALMASK;
        CrashLimit = crash_limit;
		BitID = bit_id;
		ThreadName = threadname;
	}
};

// Join timeout to ensure no hanging if quite on monitor
constexpr int JOIN_TIMEOUT = 1000;
constexpr int RESTART_TIMEOUT = 200;

ref class ThreadManagement : public UGVModule {
public:
    // Create shared memory objects
    error_state setupSharedMemory();

    // Send/Recieve data from shared memory structures
    // Process heartbeats update
    error_state processSharedMemory() override;

    // Shutdown required modules in the software
    // Note: for non-critical thread, only shut down itself
    void shutdownModules();

    // Get Shutdown signal for module, from Thread Management SM
    bool getShutdownFlag() override;

    // Thread function for TMM
    void threadFunction() override;

    // Start bot proccess with signle function
    void start();

private:
    // Additional data members
    SM_Laser^ SM_LASER_;
    SM_GPS^ SM_GPS_;
    SM_GR^ SM_GR_;
    SM_VehicleControl^ SM_VC_;
    SM_Controller^ SM_CTR_;
    array<Stopwatch^>^ TM_StopwatchList;
    array<Thread^>^ ThreadList;
    array<ThreadProperties^>^ ThreadPropertiesList;
};
