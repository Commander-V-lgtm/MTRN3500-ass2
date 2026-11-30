#pragma once
/*****************
NetworkedModule.h
*****************/

/*
This class provides additional functionality for networked modules (Laser, GPS, Vehicle control, Display) beyond the
base UGV module class. These modules should therefore be derived from this rather than the base class.
For clarification of inheritance requirements see diagram in the assignment specification.
*/

#include <UGVModule.h>

// You will need to select which address to use depending on if you are working with the simulator (127.0.0.1)
// or the physical robot in the lab (192.168.1.200).
//#define WEEDER_ADDRESS "127.0.0.1"
#define WEEDER_ADDRESS "192.168.1.200"

// Display is always running locally (run the MATLAB code separately)
#define DISPLAY_ADDRESS "127.0.0.1" 

// Autentication definitions
#define zID "5591778\n"
#define AUTH_AFFIRM "OK\n"

// More definition of the ports and config
#define LIDAR_PORT 23000
#define GNSS_PORT 24000
#define VC_PORT 25000
#define GR_PORT 26000
#define DISPLAY_PORT 28000

// Standard variables
constexpr int SendBufferSize = 64;
constexpr int RecvBufferSize = 2048;
constexpr int LidarRecvBufferSize = 4096;
constexpr int SendTimeout = 500;
constexpr int RecvTimeout = 500;
constexpr int GNSSRecvTimeout = 1500;
constexpr bool NoDelay = true;

ref class NetworkedModule abstract : public UGVModule
{
	public:
		virtual error_state connect(String^ hostName, int portNumber) = 0;	// Establish TCP connection
		virtual error_state disconnect() = 0;								// Quick disconnect of TCP
		virtual error_state communicate() = 0;								// Communicate over TCP connection (includes any error checking required on data)

	protected:
		TcpClient^ Client;					// Handle for TCP connection
		NetworkStream^ Stream;				// Handle for TCP data stream
		array<unsigned char>^ ReadData;		// Array to store sensor Data (only used for sensor modules)
};
