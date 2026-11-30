#include "LiDAR.h"

// Constructor to set up members
LiDAR::LiDAR(SM_ThreadManagement^ SM_TM, SM_Laser^ SM_lidar) {
	SM_TM_ = SM_TM;
	SM_LASER_ = SM_lidar;
	LASER_Stopwatch = gcnew Stopwatch;
	ReadData = gcnew array<unsigned char>(LidarRecvBufferSize);
	RangeX = gcnew array<double>(STANDARD_LASER_LENGTH);
	RangeY = gcnew array<double>(STANDARD_LASER_LENGTH);
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates implementation apatapted from MTRN3500
error_state LiDAR::processSharedMemory() {
	//check if the LiDAR bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_LASER) == 0)
	{
		//put the LiDAR bit high
		SM_TM_->heartbeat |= bit_LASER;
		//reset the stopwatch
		LASER_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (LASER_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// LiDAR communcation work
	error_state ret = communicate();
	if (ret == SUCCESS)
	{
		// Push the data to share memory (try)
		Monitor::Enter(SM_LASER_->lockObject);
		try {
			Array::Copy(RangeX, SM_LASER_->x, STANDARD_LASER_LENGTH);
			Array::Copy(RangeY, SM_LASER_->y, STANDARD_LASER_LENGTH);
		}
		catch(Exception^ ex) {
			Console::WriteLine("Push data failed: " + ex->Message);
			return error_state::ERR_INVALID_DATA;
		}
		finally {
			Monitor::Exit(SM_LASER_->lockObject);
		}
	}
	else
	{
		return ret;
	}

	return error_state::SUCCESS;
}

// Shutdown required modules in the software
// Note: for non-critical thread, only shut down itself
void LiDAR::shutdownModules() {
	if (CRITICALMASK & bit_LASER) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_LASER;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool LiDAR::getShutdownFlag() {
	return SM_TM_->shutdown & bit_LASER;
}

// Thread function for LiDAR
void LiDAR::threadFunction() {
	Console::WriteLine("LiDAR Thread is starting");
	error_state ret = connect(WEEDER_ADDRESS, LIDAR_PORT);
	if (ret != SUCCESS) {
		printError(ret);
		shutdownModules();
	}

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	LASER_Stopwatch->Start();

	//start the thread loop (Lidar fail redundancy)
	int failCount = 0;
	while (!getShutdownFlag())
	{
		ret = processSharedMemory();
		if (ret == SUCCESS) failCount = 0;
		else if (++failCount >= LIDAR_FAIL_MAX) { 
			printError(ret);
			shutdownModules();
		}
		Threading::Thread::Sleep(20);
	}

	// Thread ending, terminate connection
	disconnect();
	Console::WriteLine("LiDAR Thread is terminated");
}

// Establish TCP connection
error_state LiDAR::connect(String^ hostName, int portNumber) {
	// Start up and create client object
	try {
		Client = gcnew TcpClient(hostName, portNumber);
	}
	catch (Exception^ e) {
		Console::WriteLine("LiDAR start-up error: " + e->Message);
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
	Client->ReceiveBufferSize = LidarRecvBufferSize;
	Client->SendTimeout = SendTimeout;
	Client->ReceiveTimeout = RecvTimeout;
	Client->NoDelay = NoDelay;

	// Autentication
	int AuthenRep = 0;
	try {
		array<uint8_t>^ SendData = Text::Encoding::ASCII->GetBytes(zID);
		Stream->Write(SendData, 0, SendData->Length);
		Threading::Thread::Sleep(200);
		AuthenRep = Stream->Read(ReadData, 0, ReadData->Length);
		Threading::Thread::Sleep(25);
	}
	catch (Exception^ ex) {
		Console::WriteLine("Failed to connect to LiDAR: " + ex->Message);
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

// Quick check and disconnect
error_state LiDAR::disconnect() {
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

// Communicate with the LiDAR and runs data check (proccess data)
// TCP connection code adapted from assignment coms
// Data processing code adapted from MTRN3500 lecture code
error_state LiDAR::communicate() {
	// Command 'sRN LMDscandata' to read data
	if (Stream == nullptr) return error_state::ERR_CONNECTION;
	String^ Command = "sRN LMDscandata";
	array<uint8_t>^ SendData = Text::Encoding::ASCII->GetBytes(Command);

	// Try recievng the data, else quit
	int LidarRead = 0;
	try {
		Stream->WriteByte(0x02);
		Stream->Write(SendData, 0, SendData->Length);
		Stream->WriteByte(0x03);
		
		// Loop read to ensure data read up till terminator (0x03)
		do {
			int n = Stream->Read(ReadData, LidarRead, ReadData->Length - LidarRead);
			if (n == 0) return error_state::ERR_NO_DATA;
			LidarRead += n;
		} while (ReadData[LidarRead - 1] != 0x03 && LidarRead < ReadData->Length);
	}
	catch (Exception^ ex) {
		Console::WriteLine("Failed to communicate to LiDAR: " + ex->Message);
		return error_state::ERR_INVALID_DATA;
	}
	if (LidarRead == 0) return error_state::ERR_NO_DATA;
	LMDscandata = Text::Encoding::ASCII->GetString(ReadData, 0, LidarRead);

	// Process data (parse)
	array<wchar_t>^ Space = { ' ' };
	array<String^>^ StringArray = LMDscandata->Split(Space);

	if (StringArray->Length < 26) return error_state::ERR_INVALID_DATA;
	double StartAngle, Resolution;
	int NumberData;
	try
	{
		StartAngle = Convert::ToInt32(StringArray[23], 16) / 10000.0;
		Resolution = Convert::ToInt32(StringArray[24], 16) / 10000.0;
		NumberData = Convert::ToInt32(StringArray[25], 16);
	}
	catch (Exception^ ex) {
		Console::WriteLine("LiDAR data parse failed: " + ex->Message);
		return error_state::ERR_INVALID_DATA;
	}
	if (NumberData != STANDARD_LASER_LENGTH) return error_state::ERR_INVALID_DATA;
	if (StringArray->Length < 26 + NumberData) return error_state::ERR_INVALID_DATA;

	// Proccess data (cartisian form) (Try and catch parse error)
	//Console::WriteLine("angle: {0}; resolution:{1}, {2}", StartAngle, Resolution, NumberData);
	//Console::WriteLine("LiDAR Readout:");
	try
	{
		for (int i = 0; i < NumberData; i++) {
			double range = Convert::ToInt32(StringArray[26 + i], 16);
			RangeX[i] = range * Math::Sin((i * Resolution + StartAngle) * Math::PI / 180.0);
			RangeY[i] = -range * Math::Cos((i * Resolution + StartAngle) * Math::PI / 180.0);
			//Console::WriteLine("{0}: [{1, 3:f3}, {2, 3:f3}]", i, RangeX[i], RangeY[i]);
		}
	}
	catch (Exception^ ex) {
		Console::WriteLine("LiDAR data parse failed: " + ex->Message);
		return error_state::ERR_INVALID_DATA;
	}

	return error_state::SUCCESS;
}