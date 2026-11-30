#include "GRU01.h"

// Constructor to set up members
GRU01::GRU01(SM_ThreadManagement^ SM_TM, SM_GR^ SM_GR) {
	SM_TM_ = SM_TM;
	SM_GR_ = SM_GR;
	GR_Stopwatch = gcnew Stopwatch;
	ReadData = gcnew array<unsigned char>(RecvBufferSize);
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates implementation apatapted from MTRN3500
error_state GRU01::processSharedMemory() {
	//check if the GRU01 bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_GR) == 0)
	{
		//put the GRU01 bit high
		SM_TM_->heartbeat |= bit_GR;
		//reset the stopwatch
		GR_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (GR_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// GRU01 communcation work
	error_state ret = communicate();
	if (ret == SUCCESS)
	{
		// Push the data to share memory
		Monitor::Enter(SM_GR_->lockObject);
		SM_GR_->Northing = Northing;
		SM_GR_->Easting = Easting;
		SM_GR_->Altitude = Altitude;
		Monitor::Exit(SM_GR_->lockObject);
	}
	else
	{
		printError(ret);
		return ret;
	}

	return error_state::SUCCESS;
}

// Shutdown required modules in the software
// Note: non-critical thread, only shut down itself
void GRU01::shutdownModules() {
	if (CRITICALMASK & bit_GR) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_GR;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool GRU01::getShutdownFlag() {
	return SM_TM_->shutdown & bit_GR;
}

// Thread function for GPS
void GRU01::threadFunction() {
	Console::WriteLine("GRU01 Thread is starting");
	error_state ret = connect(WEEDER_ADDRESS, GR_PORT);
	if (ret != SUCCESS) {
		printError(ret);
		shutdownModules();
	}

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	GR_Stopwatch->Start();

	//start the thread loop (with the printing)
	while (!getShutdownFlag())
	{
		processSharedMemory();
		Console::WriteLine("GRU01: N {0:F3}, E {1:F3}, Altitude {2:F3}; Validity: {3}", Northing, Easting, Altitude, Validity);
		Thread::Sleep(20);
	}

	// Thread ending, terminate connection
	disconnect();
	Console::WriteLine("GRU01 Thread is terminated");
}

// Establish TCP connection
error_state GRU01::connect(String^ hostName, int portNumber) {
	// Start up and create client object
	try {
		Client = gcnew TcpClient(hostName, portNumber);
	}
	catch (Exception^ e) {
		Console::WriteLine("GRU01 start-up error: " + e->Message);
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
	Client->ReceiveTimeout = GNSSRecvTimeout;
	Client->NoDelay = NoDelay;

	return error_state::SUCCESS;
}

// Quick check and disconnect
error_state GRU01::disconnect() {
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
// TCP connection and comms code adapted from lidar
error_state GRU01::communicate() {
	if (Stream == nullptr) return error_state::ERR_CONNECTION;

	// Parse data until $GNGGA or $GPGGA
	GRU01data = "awaitingData";
	array<wchar_t>^ Sep = { ',' };
	array<String^>^ StringArray = GRU01data->Split(Sep);

	// Try recievng the data, else quit
	// While loop read data continuously until end of conn or end of line (\n)
	int GRByte = 0;
	try {
		while (StringArray[0] != "$GNGGA" && StringArray[0] != "$GPGGA") {
			Text::StringBuilder^ line = gcnew Text::StringBuilder();
			while ((GRByte = Stream->ReadByte()) != -1 && GRByte != '\n') {
				if (GRByte != '\r') line->Append((wchar_t)GRByte);
				if (line->Length > 200) line->Clear();
			}
			if (GRByte == -1) return error_state::ERR_NO_DATA;
			StringArray = line->ToString()->Split(Sep);
		}
	}
	catch (Exception^ ex) {
		Console::WriteLine("Failed to connect to GRU01: " + ex->Message);
		shutdownModules();
		return error_state::ERR_INVALID_DATA;
	}
	

	// Process data (parse)
	try {
		// Check data for validity before parsing
		if (StringArray->Length < 15) return error_state::ERR_INVALID_DATA;
		Validity = Convert::ToInt32(StringArray[6], CultureInfo::InvariantCulture);
		if (Validity == 0) return error_state::ERR_INVALID_DATA;

		// Number to degree parsing
		int direction = (StringArray[3] == "N") ? 1 : -1;
		Northing = direction * parseCoordinate(StringArray[2]);
		direction = (StringArray[5] == "E") ? 1 : -1;
		Easting = direction * parseCoordinate(StringArray[4]);
		Altitude = Convert::ToDouble(StringArray[9], CultureInfo::InvariantCulture);
	}
	catch (FormatException^ ex) {
		Console::WriteLine("Invalid GRU01 $GNGGA or $GPGGA return: " + ex->Message);
		return error_state::ERR_INVALID_DATA;
	}

	return error_state::SUCCESS;
}

// Helper fn. for parsing ddmm.mmmm or dddmm.mmmm to degrees
double GRU01::parseCoordinate(String^ coord) {
	double angle = Convert::ToDouble(coord, CultureInfo::InvariantCulture);

	double degree = Math::Floor(angle / 100.0);
	double minute = angle - degree * 100.0;

	return degree + minute / 60.0;
}