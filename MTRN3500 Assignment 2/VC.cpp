#include "VC.h"

// Constructor to set up members
VehicleControl::VehicleControl(SM_ThreadManagement^ SM_TM, SM_VehicleControl^ SM_VC) {
	SM_TM_ = SM_TM;
	SM_VC_ = SM_VC;
	VC_Stopwatch = gcnew Stopwatch;
	wtdog = false;
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates
error_state VehicleControl::processSharedMemory() {
	//check if the Display bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_VC) == 0)
	{
		//put the Display bit high
		SM_TM_->heartbeat |= bit_VC;
		//reset the stopwatch
		VC_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (VC_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// VC shared memory communcation work
	Monitor::Enter(SM_VC_->lockObject);
	Speed = SM_VC_->Speed;
	Steering = SM_VC_->Steering;
	Monitor::Exit(SM_VC_->lockObject);

	return error_state::SUCCESS;
}

// Shutdown required modules in the software
// Note: for non-critical thread, only shut down itself
void VehicleControl::shutdownModules() {
	if (CRITICALMASK & bit_VC) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_VC;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool VehicleControl::getShutdownFlag() {
	return (SM_TM_->shutdown & bit_VC);
}

// Thread function for VC
void VehicleControl::threadFunction() {
	Console::WriteLine("VehicleControl Thread is starting");
	error_state ret = connect(WEEDER_ADDRESS, VC_PORT);
	if (ret != SUCCESS) {
		printError(ret);
		shutdownModules();
	}

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	VC_Stopwatch->Start();

	//start the thread loop (Read from SM then send via VehicleCotnrol)
	while (!getShutdownFlag())
	{
		ret = processSharedMemory();
		if (ret != SUCCESS) {
			printError(ret);
			shutdownModules();
		}
		ret = communicate();
		if (ret != SUCCESS) {
			printError(ret);
			shutdownModules();
		}
		Thread::Sleep(20);
	}

	// Thread ending, terminate connection
	// Failsafe: ensure that the thread always end on a stop command
	Speed = 0;
	Steering = 0;
	communicate();
	disconnect();
	Console::WriteLine("VehicleControl Thread is terminated");
}

// Establish TCP connection
error_state VehicleControl::connect(String^ hostName, int portNumber) {
	// Start up and create client object
	try {
		Client = gcnew TcpClient(hostName, portNumber);
	}
	catch (Exception^ e) {
		Console::WriteLine("VC start-up error: " + e->Message);
		return error_state::ERR_STARTUP;
	}

	// Connect and get the stream
	Stream = Client->GetStream();
	if (Stream == nullptr) {
		disconnect();
		return error_state::ERR_STARTUP;
	}

	// Defines client variables
	Client->SendBufferSize = SendBufferSize;
	Client->ReceiveBufferSize = RecvBufferSize;
	Client->SendTimeout = SendTimeout;
	Client->ReceiveTimeout = RecvTimeout;
	Client->NoDelay = NoDelay;

	// Autentication
	int AuthenRep = 0;
	array<uint8_t>^ ReadData = gcnew array<unsigned char>(RecvBufferSize);
	try {
		array<uint8_t>^ SendData = Text::Encoding::ASCII->GetBytes(zID);
		Stream->Write(SendData, 0, SendData->Length);
		Threading::Thread::Sleep(200);
		AuthenRep = Stream->Read(ReadData, 0, ReadData->Length);
		Threading::Thread::Sleep(25);
	}
	catch (Exception^ ex) {
		Console::WriteLine("Failed to connect to UGV Control: " + ex->Message);
		disconnect();
		return error_state::ERR_AUTHENTICATION;
	}

	if (AuthenRep == 0) {
		disconnect();
		return error_state::ERR_AUTHENTICATION;
	}
	String^ AuthenS = Text::Encoding::ASCII->GetString(ReadData, 0, AuthenRep);

	// Authentication failed: quit connections
	if (AuthenS != AUTH_AFFIRM) {
		disconnect();
		return error_state::ERR_AUTHENTICATION;
	}

	return error_state::SUCCESS;
}

// Quick disconnect of TCP
error_state VehicleControl::disconnect() {
	if (Stream != nullptr) {
		Stream->Close();
		Stream = nullptr;
	}
	if (Client != nullptr) {
		Client->Close();
		Client = nullptr;
	}
	return error_state::SUCCESS;
}

// Communication and data validation
error_state VehicleControl::communicate() {
	// Quick logic check
	if (Math::Abs(Speed) > 1.0 || Math::Abs(Steering) > 40.0) {
		Console::WriteLine("Control value larger than maximum allowed");
		return error_state::ERR_INVALID_DATA;
	}

	// Command '# <steer> <speed> <wdog> #' to command movement
	// Note: simulator turn angle opposite to command
	if (Stream == nullptr) return error_state::ERR_CONNECTION;
	String^ Command = "# " + (STEER_MOD * Steering) + " " + Speed + " " + wtdog + " #";
	array<uint8_t>^ SendData = Text::Encoding::ASCII->GetBytes(Command);
	// Debuging: printing of commands
	//Console::WriteLine(Command);

	// Try writing to the command stream
	try {
		Stream->Write(SendData, 0, SendData->Length);
	}
	catch (Exception^ ex) {
		Console::WriteLine("Failed to send UGV Control: " + ex->Message);
		return error_state::ERR_CONNECTION;
	}

	// Flip the wtdog
	if (wtdog == 1) wtdog = 0;
	else wtdog = 1;
	return error_state::SUCCESS;
}