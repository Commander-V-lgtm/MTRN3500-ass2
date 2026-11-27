#include "Display.h"

// Constructor to set up members
Display::Display(SM_ThreadManagement^ SM_TM, SM_Laser^ SM_lidar, SM_GPS^ SM_GPS) {
	SM_TM_ = SM_TM;
	SM_LASER_ = SM_lidar;
	SM_GPS_ = SM_GPS;
	DIS_Stopwatch = gcnew Stopwatch;
	SendData = gcnew array<unsigned char>(SendBufferSize);
	ReadData = gcnew array<unsigned char>(RecvBufferSize);
	x = gcnew array<double>(STANDARD_LASER_LENGTH);
	y = gcnew array<double>(STANDARD_LASER_LENGTH);
	negY = gcnew array<double>(STANDARD_LASER_LENGTH);
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates
error_state Display::processSharedMemory() {
	//check if the Display bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_DISPLAY) == 0)
	{
		//put the Display bit high
		SM_TM_->heartbeat |= bit_DISPLAY;
		//reset the stopwatch
		DIS_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (DIS_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// Display communcation work
	// Recieve Lidar data from SM (try)
	Monitor::Enter(SM_LASER_->lockObject);
	try {
		Array::Copy(SM_LASER_->x, x, STANDARD_LASER_LENGTH);
		Array::Copy(SM_LASER_->y, y, STANDARD_LASER_LENGTH);
	}
	catch (Exception^ ex) {
		Console::WriteLine("Pull data failed: " + ex->Message);
		return error_state::ERR_INVALID_DATA;
	}
	finally {
		Monitor::Exit(SM_LASER_->lockObject);
	}

	// Recieve GNSS data from SM
	Monitor::Enter(SM_GPS_->lockObject);
	Northing = SM_GPS_->Northing;
	Easting = SM_GPS_->Easting;
	Height = SM_GPS_->Height;
	Monitor::Exit(SM_GPS_->lockObject);

	return error_state::SUCCESS;
}

// Shutdown required modules in the software
// Note: non-critical thread, only shut down itself
void Display::shutdownModules() {
	if (CRITICALMASK & bit_DISPLAY) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_DISPLAY;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool Display::getShutdownFlag() {
	return (SM_TM_->shutdown & bit_DISPLAY);
}

// Thread function for TMM
void Display::threadFunction() {
	Console::WriteLine("Display Thread is starting");
	error_state ret = connect(DISPLAY_ADDRESS, DISPLAY_PORT);
	if (ret != SUCCESS) {
		printError(ret);
		shutdownModules();
	}

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	DIS_Stopwatch->Start();

	//start the thread loop (Read from SM then display)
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
	disconnect();
	Console::WriteLine("Display Thread is terminated");
}

// Establish TCP connection
error_state Display::connect(String^ hostName, int portNumber) {
	// Start up and create client object
	try {
		Client = gcnew TcpClient(hostName, portNumber);
	}
	catch (Exception^ e) {
		Console::WriteLine("Display start-up error: " + e->Message);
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
	return error_state::SUCCESS;
}

// Quick disconnect of TCP
error_state Display::disconnect() {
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

// Communicate with the Display and runs data check
error_state Display::communicate() {
	// Do change of axis for better display
	for (int i = 0; i < STANDARD_LASER_LENGTH; i++) {
		negY[i] = -y[i];
	}
	try {
		sendDisplayData(negY, x);
	}
	catch (Exception^ e) {
		Console::WriteLine("Display comms error: " + e->Message);
		return error_state::ERR_CONNECTION;
	}
	
	return error_state::SUCCESS;
}

// MATLAB communication Helper fn.
// Use of code provided in Appendix B of the assignemnt
void Display::sendDisplayData(array<double>^ xData, array<double>^ yData)
{
	// Serialize the data arrays to a byte array
	// (format required for sending)
	array<Byte>^ dataX = gcnew array<Byte>(xData->Length * sizeof(double));
	Buffer::BlockCopy(xData, 0, dataX, 0, dataX->Length);
	array<Byte>^ dataY = gcnew array<Byte>(yData->Length * sizeof(double));
	Buffer::BlockCopy(yData, 0, dataY, 0, dataY->Length);
	
	// Send byte data over connection
	Stream->Write(dataX, 0, dataX->Length);
	Thread::Sleep(10);
	Stream->Write(dataY, 0, dataY->Length);
}