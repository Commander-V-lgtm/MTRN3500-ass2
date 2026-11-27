#include "Controller.h"

// Constructor to set up members
Controller::Controller(SM_ThreadManagement^ SM_TM, SM_Controller^ SM_CTR) {
	SM_TM_ = SM_TM;
	SM_CTR_ = SM_CTR;
	_CTR_INT = new ControllerInterface(1, CONTROL_SEL);
	_CTR_State = new controllerState();
	CTR_Stopwatch = gcnew Stopwatch;
	CmdSpeed = 0;
	CmdSteering = 0;
}

// Destructor and finaliser handles non managed heap objects
Controller::~Controller() { this->!Controller(); };
Controller::!Controller() {
	delete _CTR_INT;
	_CTR_INT = nullptr;
	delete _CTR_State;
	_CTR_State = nullptr;
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates
error_state Controller::processSharedMemory() {
	//check if the controller bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_CONTROLLER) == 0)
	{
		//put the controller bit high
		SM_TM_->heartbeat |= bit_CONTROLLER;
		//reset the stopwatch
		CTR_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (CTR_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// Push command value to shared memory; communcation work
	Monitor::Enter(SM_CTR_->lockObject);
	SM_CTR_->CmdSteering = CmdSteering;
	SM_CTR_->CmdSpeed = CmdSpeed;
	Monitor::Exit(SM_CTR_->lockObject);

	return error_state::SUCCESS;
}

// Shutdown required modules in the software
// Note: non-critical thread, only shut down itself
void Controller::shutdownModules() {
	if (CRITICALMASK & bit_CONTROLLER) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_CONTROLLER;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool Controller::getShutdownFlag() {
	return (SM_TM_->shutdown & bit_CONTROLLER);
}

// Thread function for Controller
void Controller::threadFunction() {
	Console::WriteLine("Controller Thread is starting");
	if (connectivity() == false) {
		Console::WriteLine("Controller failed to register");
		shutdownModules();
	}

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	CTR_Stopwatch->Start();

	Console::WriteLine("Control method (0:xbox; 1:Keyboard): {0}", CONTROL_SEL);
	//start the thread loop
	while (!getShutdownFlag())
	{
		// Check for connectivity; failure: reset bot commands
		if (connectivity() == false) {
			Console::WriteLine("Controller connection have failed");
			CmdSpeed = 0;
			CmdSteering = 0;
			shutdownModules();
		}
		else {
			// Get state and parse (depends on controller) for required commands
			*_CTR_State = _CTR_INT->GetState();
			if (CONTROL_SEL == 0) {
				// xbox (xbutton to quit)
				CmdSteering = _CTR_State->rightThumbX * 40.0;
				CmdSpeed = _CTR_State->leftTrigger - _CTR_State->rightTrigger;
				if (_CTR_State->buttonX) {
					Console::WriteLine("Controller command shutdown!");
					CmdSpeed = 0;
					CmdSteering = 0;
					shutdownModules();
				}
			}
			else {
				// keyboard
				CmdSteering = _CTR_State->rightThumbX * 40.0;
				CmdSpeed = _CTR_State->rightThumbY;
			}
		}

		// Push the data to share memory (try to even if controller dc above)
		error_state ret = processSharedMemory();
		if (ret != SUCCESS) {
			printError(ret);
			shutdownModules();
		}
		Threading::Thread::Sleep(20);
	}

	// Thread ending, terminate thread
	Console::WriteLine("Controller Thread is terminated");
}

// helper function to bypass the isConnect anomaly return
// Note: ControllerInterface documentation wrong; keyboard is always false connectivity
bool Controller::connectivity() {
	if (CONTROL_SEL == 0) return _CTR_INT->IsConnected();
	else return true;
}