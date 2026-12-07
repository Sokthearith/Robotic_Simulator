// RoboSimDevice: the one include for a board port (HARDWARE_ABSTRACTION.md §6).
//
//     #include <RoboSimDevice.h>
//     using namespace robosim;
//
//     PidChannel    ch0(motor0, encoder0);          // IMotor + IEncoder from the port
//     RoboSimDevice device("esp32-stepper", "custom-pcb-r1", FW_VERSION);
//
//     setup:  device.addChannel(ch0);               // + ChannelInfo for CAPABILITIES
//             device.begin(transport, board);       // ITransport, IBoard
//     loop:   device.poll();                        // protocol, watchdog, faults, telemetry
//     1 kHz:  device.controlTick(0.001f);           // the control task (see device/Device.h)
//
// Pure C++17: no Arduino headers, no heap. The board port supplies an
// ITransport (e.g. a Stream adapter) and an IBoard (clock, E-stop, uid, lock).
#pragma once

#include "channel/Channel.h"
#include "channel/IController.h"
#include "channel/IEncoder.h"
#include "channel/IMotor.h"
#include "channel/PidController.h"
#include "channel/Types.h"
#include "device/ChannelInfo.h"
#include "device/Device.h"
#include "device/IBoard.h"
#include "device/ITransport.h"
#include "protocol/protocol.h"
#include "sim/SimAxis.h"
