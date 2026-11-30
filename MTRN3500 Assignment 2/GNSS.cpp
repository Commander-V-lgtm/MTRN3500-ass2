#include "GNSS.h"

// Constructor to set up members
GNSS::GNSS(SM_ThreadManagement^ SM_TM, SM_GPS^ SM_GPS) {
	SM_TM_ = SM_TM;
	SM_GPS_ = SM_GPS;
	GPS_Stopwatch = gcnew Stopwatch;
	ReadData = gcnew array<unsigned char>(RecvBufferSize);
}

// Send/Recieve data from shared memory structures
// Process heartbeat updates implementation apatapted from MTRN3500
error_state GNSS::processSharedMemory() {
	//check if the GPS bit in the hearbeat byte is low
	if ((SM_TM_->heartbeat & bit_GPS) == 0)
	{
		//put the GPS bit high
		SM_TM_->heartbeat |= bit_GPS;
		//reset the stopwatch
		GPS_Stopwatch->Restart();
	}

	// else check if the time elasped exceed the crash time limit
	else {
		if (GPS_Stopwatch->ElapsedMilliseconds > TM_CRASHLIMIT)
		{
			//shut down all threads
			shutdownModules();
			return error_state::ERR_TM_FAILURE;
		}
	}

	// GPS communcation work
	error_state ret = communicate();
	if (ret == SUCCESS)
	{
		// Push the data to share memory
		Monitor::Enter(SM_GPS_->lockObject);
		SM_GPS_->Northing = Northing;
		SM_GPS_->Easting = Easting;
		SM_GPS_->Height = Height;
		Monitor::Exit(SM_GPS_->lockObject);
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
void GNSS::shutdownModules() {
	if (CRITICALMASK & bit_GPS) {
		SM_TM_->shutdown |= bit_ALL;
	}
	else {
		SM_TM_->shutdown |= bit_GPS;
	}
}

// Get Shutdown signal for module, from Thread Management SM
bool GNSS::getShutdownFlag() {
	return SM_TM_->shutdown & bit_GPS;
}

// Thread function for GPS
void GNSS::threadFunction() {
	Console::WriteLine("GNSS Thread is starting");
	error_state ret = connect(WEEDER_ADDRESS, GNSS_PORT);
	if (ret != SUCCESS) {
		printError(ret);
		shutdownModules();
	}

	//wait for the barrier
	SM_TM_->ThreadBarrier->SignalAndWait();

	//start the stopwatch
	GPS_Stopwatch->Start();

	//start the thread loop (with the printing)
	while (!getShutdownFlag())
	{
		processSharedMemory();
		Console::WriteLine("GNSS: N {0:F3}, E {1:F3}, Height {2:F3}; CRC verif: reci {3:X8}, calc {4:X8}", Northing, Easting, Height, CRC, calcCRC);
		Thread::Sleep(20);
	}

	// Thread ending, terminate connection
	disconnect();
	Console::WriteLine("GNSS Thread is terminated");
}

// Establish TCP connection
error_state GNSS::connect(String^ hostName, int portNumber) {
	// Start up and create client object
	try {
		Client = gcnew TcpClient(hostName, portNumber);
	}
	catch (Exception^ e) {
		Console::WriteLine("GNSS start-up error: " + e->Message);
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
error_state GNSS::disconnect() {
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

// Communicate with the GNSS and runs data check
error_state GNSS::communicate() {
	if (Stream == nullptr) return error_state::ERR_CONNECTION;

	GNSSData Data;
	unsigned char* Dataptr = (unsigned char*)&Data;

	try {
		// Roll bytes through Header until it matches the sync pattern
		unsigned int Header = 0;
		int readByte;
		do {
			readByte = Stream->ReadByte();
			if (readByte == -1) return error_state::ERR_NO_DATA;
			Header = (Header << 8) | (unsigned int)readByte;
		} while (Header != 0xAA44121C);

		// Write it into the struct, then fill the rest byte by byte
		Dataptr[0] = 0xAA; Dataptr[1] = 0x44; Dataptr[2] = 0x12; Dataptr[3] = 0x1C;
		for (int i = 4; i < sizeof(GNSSData); i++) {
			readByte = Stream->ReadByte();
			if (readByte == -1) return error_state::ERR_NO_DATA;
			Dataptr[i] = (unsigned char)readByte;
		}
	}
	catch (Exception^ ex) {
		Console::WriteLine("GNSS read error: " + ex->Message);
		return error_state::ERR_NO_DATA;
	}

	// Set data into member var
	Northing = Data.Northing;
	Easting = Data.Easting;
	Height = Data.Height;
	CRC = Data.CRC;

	// Calculate the CRC
	calcCRC = CalculateBlockCRC32(sizeof(GNSSData) - 4, Dataptr);
	if (CRC != calcCRC) return error_state::ERR_INVALID_DATA;

	return error_state::SUCCESS;
}

unsigned long GNSS::CRC32Value(int i)
{
	int j;
	unsigned long ulCRC;
	ulCRC = i;
	for (j = 8; j > 0; j--)
	{
		if (ulCRC & 1)
			ulCRC = (ulCRC >> 1) ^ CRC32_POLYNOMIAL;
		else
			ulCRC >>= 1;
	}
	return ulCRC;
}

unsigned long GNSS::CalculateBlockCRC32(
	unsigned long ulCount, /* Number of bytes in the data block */
	unsigned char* ucBuffer) /* Data block */
{
	unsigned long ulTemp1;
	unsigned long ulTemp2;
	unsigned long ulCRC = 0;
	while (ulCount-- != 0)
	{
		ulTemp1 = (ulCRC >> 8) & 0x00FFFFFFL;
		ulTemp2 = CRC32Value(((int)ulCRC ^ * ucBuffer++) & 0xff);
		ulCRC = ulTemp1 ^ ulTemp2;
	}
	return(ulCRC);
}