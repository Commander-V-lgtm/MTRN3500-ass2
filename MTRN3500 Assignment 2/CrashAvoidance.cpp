#include "CrashAvoidance.h"

// Constructor to set up members
CrashAvoidance::CrashAvoidance(SM_ThreadManagement^ SM_TM, SM_Controller^ SM_CTR, SM_Laser^ SM_LiDAR, SM_VehicleControl^ SM_VC) {
	SM_TM_ = SM_TM;
	SM_CTR_ = SM_CTR;
	SM_LiDAR_ = SM_LiDAR;
	SM_VC_ = SM_VC;
	CA_Stopwatch = gcnew Stopwatch;
	RangeX = gcnew array<double>(STANDARD_LASER_LENGTH);
	RangeY = gcnew array<double>(STANDARD_LASER_LENGTH);
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates
error_state CrashAvoidance::processSharedMemory() {
	//check if the CA bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_CRASHAVOIDANCE) == 0)
	{
		//put the CA bit high
		SM_TM_->heartbeat |= bit_CRASHAVOIDANCE;
		//reset the stopwatch
		CA_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (CA_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// CA communcation work
	// Push VC command data to SM
	Monitor::Enter(SM_VC_->lockObject);
	SM_VC_->Speed = Speed;
	SM_VC_->Steering = Steering;
	Monitor::Exit(SM_VC_->lockObject);

	// Recieve Lidar data from SM (try)
	Monitor::Enter(SM_LiDAR_->lockObject);
	try {
		Array::Copy(SM_LiDAR_->x, RangeX, STANDARD_LASER_LENGTH);
		Array::Copy(SM_LiDAR_->y, RangeY, STANDARD_LASER_LENGTH);
	}
	catch (Exception^ ex) {
		Console::WriteLine("Pull data failed: " + ex->Message);
		return error_state::ERR_INVALID_DATA;
	}
	finally {
		Monitor::Exit(SM_LiDAR_->lockObject);
	}

	// Recieve command data from SM
	Monitor::Enter(SM_CTR_->lockObject);
	CmdSpeed = SM_CTR_->CmdSpeed;
	CmdSteering = SM_CTR_->CmdSteering;
	Monitor::Exit(SM_CTR_->lockObject);

	return error_state::SUCCESS;
}

// Shutdown required modules in the software
// Note: for non-critical thread, only shut down itself
void CrashAvoidance::shutdownModules() {
	if (CRITICALMASK & bit_CRASHAVOIDANCE) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_CRASHAVOIDANCE;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool CrashAvoidance::getShutdownFlag() {
	return (SM_TM_->shutdown & bit_CRASHAVOIDANCE);
}

// Thread function for CrashAvoidance
void CrashAvoidance::threadFunction() {
	Console::WriteLine("CrashAvoidance Thread is starting");

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	CA_Stopwatch->Start();

	//start the thread loop (Calculation for the crashAvoidence algo)
	while (!getShutdownFlag())
	{
		// Get and Send data
		error_state ret = processSharedMemory();
		if (ret != error_state::SUCCESS) {
			Console::WriteLine("CrashAvoidance error on ShareMemory read.");
			shutdownModules();
			continue;
		}

		// Calulation indepdant set up
		Steering = CmdSteering;
		Command = NULL_COMMAND;

		// Calculate suppose command (steering not affected)
		// 1. check critical threhold forward
		if (criticalCalc()) {
			if (CmdSpeed > 0) Speed = 0;
			else if (CmdSpeed < -slowSpeed) Speed = -slowSpeed;
			else Speed = CmdSpeed;
		}
		// 2. check path
		// 2.1 Check straight path (stop and slow)
		else if (Math::Abs(CmdSteering) <= turnLimit && straightCalc()) {
			if (Command == STOP_COMMAND && CmdSpeed > 0) Speed = 0;
			else if (CmdSpeed > slowSpeed) Speed = slowSpeed;
			else Speed = CmdSpeed;
		}
		// 2.2 Check curved path (stop and slow)
		else if (Math::Abs(CmdSteering) > turnLimit && curveCalc()) {
			if (Command == STOP_COMMAND && CmdSpeed > 0) Speed = 0;
			else if (CmdSpeed > slowSpeed) Speed = slowSpeed;
			else Speed = CmdSpeed;
		}
		// 3. no issue
		else {
			Command = NULL_COMMAND;
			Speed = CmdSpeed;
		}
		//Console::WriteLine("Speed: {0}; Steer: {1}", Speed, Steering);
		Thread::Sleep(20);
	}

	// Thread ending, terminate connection
	Console::WriteLine("CrashAvoidance Thread is terminated");
}

// Critical calc (infront cricital threhold)
bool CrashAvoidance::criticalCalc() {
	double critWidth = UGVWidth / 2 + critOffset;

	// Check all points fin any within width and critdistance
	for (int i = 0; i < RangeY->Length; i++) {
		if (RangeX[i] > MIN_VALID_X && Math::Abs(RangeY[i]) <= critWidth &&
			RangeX[i] < critThreshold)
		{
			Command = STOP_COMMAND;
			return true;
		}
	}
	return false;
}

// Straign line path calc (set command 0 for no obstical; 1 for slow; 2 for stop)
bool CrashAvoidance::straightCalc() {
	double halfWidth = UGVWidth / 2;

	// Check all points fin any within width and distance
	for (int i = 0; i < RangeY->Length; i++) {
		double x = RangeX[i];
		if (x < MIN_VALID_X || Math::Abs(RangeY[i]) > halfWidth) continue;
		if (x < stopThreshold) {
			Command = STOP_COMMAND;
			return true; 
		}
		else if (RangeX[i] < slowThreshold) {
			Command = SLOW_COMMAND;
		}
	}

	// check if slow command activated
	if (Command == SLOW_COMMAND) return true;
	else return false;
}

// Curved line calc (set command 0 for no obstical; 1 for slow; 2 for stop)
bool CrashAvoidance::curveCalc() {
	// Calculate new coordinate system (note positive turn is -ve Y)
	double r = -UGVLength / Math::Tan(CmdSteering * Math::PI / 180.0);
	double absR = Math::Abs(r);
	double minR = Math::Max(0.0, absR - UGVWidth / 2);
	double maxR = absR + UGVWidth / 2;
	double minR2 = minR * minR;
	double maxR2 = maxR * maxR;
	double theta1 = slowThreshold / absR;
	double theta2 = stopThreshold / absR;
	double side = (r < 0) ? 1.0 : -1.0;

	// Logic find + check
	for (int i = 0; i < STANDARD_LASER_LENGTH; i++) {
		// Find if the point lies on path
		double dx = RangeX[i];
		double dy = RangeY[i] - r;
		double d2 = dx * dx + dy * dy;

		// Skip invalid or outside range
		if (dx < MIN_VALID_X) continue;
		if (d2 < minR2 || d2 > maxR2) continue;

		// Find if the point is within threshold
		double alpha = Math::Atan2(dx, side * dy);
		if (alpha < theta2) {
			Command = STOP_COMMAND;
			return true;
		}
		else if (alpha < theta1) {
			Command = SLOW_COMMAND;
		}
	}

	// check if slow command activated
	if (Command == SLOW_COMMAND) return true;
	else return false;
}