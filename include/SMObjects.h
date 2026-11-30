#pragma once
/*****************
SMObjects.h
*****************/

/*
This file outlines the objects that should be utilised for shared memory between your
individual modules. These should all be created by the thread management module and 
shared to other modules as required.
*/

#using <System.dll>
#include <iostream>
#include <cstdint>

using namespace System;
using namespace System::Threading;
using namespace System::Net::Sockets;
using namespace System::Net;
using namespace System::Text;
using namespace System::Diagnostics;

// Deinition of controller input to be used
// 1 for keyboard and 0 for xbox controller
#define CONTROL_SEL 0

// Steering corrction
// Simulator steer direction opposite to command (ie -40 command give 40 steer)
#define STEER_MOD -1

// Defines which processes are critical and not critical
// Ordering of processes in the mask should be based on the order in the UnitFlags type below.
// Changed based on what processes are and are not critical
constexpr uint8_t CRITICALMASK = 0b01111011;
constexpr uint8_t NONCRITICALMASK = ~CRITICALMASK;

constexpr uint8_t bit_ALL =             0b11111111;
constexpr uint8_t bit_TM =              0b00000001;
constexpr uint8_t bit_LASER =           0b00000010;
constexpr uint8_t bit_GPS =             0b00000100;
constexpr uint8_t bit_VC =              0b00001000;
constexpr uint8_t bit_CONTROLLER =      0b00010000;
constexpr uint8_t bit_DISPLAY =         0b00100000;
constexpr uint8_t bit_CRASHAVOIDANCE =  0b01000000;
constexpr uint8_t bit_GR =              0b10000000;

// Define the crash limit for the thread management thread
constexpr uint16_t TM_CRASHLIMIT = 2500;

ref class SM_ThreadManagement
{
public:
    Object^ lockObject;
    uint8_t shutdown = 0;
    Barrier^ ThreadBarrier;
    array<Stopwatch^>^ WatchList;
    uint8_t heartbeat = 0;

    SM_ThreadManagement() {
        lockObject = gcnew Object();
    }
};

// This is the size of the data recieved from the laser
#define STANDARD_LASER_LENGTH 361

ref class SM_Laser
{
public:
    Object^ lockObject;
    array<double>^ x;
    array<double>^ y;

    SM_Laser() {
        lockObject = gcnew Object();
        x = gcnew array<double>(STANDARD_LASER_LENGTH);
        y = gcnew array<double>(STANDARD_LASER_LENGTH);
    }
};

ref class SM_GPS
{
public:
    Object^ lockObject;
    double Northing;
    double Easting;
    double Height;

    SM_GPS() {
        lockObject = gcnew Object();
    }
};

ref class SM_VehicleControl
{
public:
    Object^ lockObject;
    double Speed;
    double Steering;

    SM_VehicleControl() {
        lockObject = gcnew Object();
        Speed = 0;
        Steering = 0;
    }
};

ref class SM_Controller
{
public:
    Object^ lockObject;
    double CmdSpeed;
    double CmdSteering;

    SM_Controller() {
        lockObject = gcnew Object();
        CmdSpeed = 0;
        CmdSteering = 0;
    }
};

ref class SM_GR
{
public:
    Object^ lockObject;
    double Northing;
    double Easting;
    double Altitude;

    SM_GR() {
        lockObject = gcnew Object();
    }
};