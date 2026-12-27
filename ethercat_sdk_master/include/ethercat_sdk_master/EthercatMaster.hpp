/*
 ** Copyright 2020 Robotic Systems Lab - ETH Zurich:
 ** Lennart Nachtigall, Jonas Junger
 ** Redistribution and use in source and binary forms, with or without modification, are permitted provided that the following conditions
 *are met:
 **
 ** 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following disclaimer.
 **
 ** 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following disclaimer in the
 *documentation and/or other materials provided with the distribution.
 **
 ** 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote products derived from
 *this software without specific prior written permission.
 **
 ** THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 *ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
 *USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include "ethercat_sdk_master/EthercatDevice.hpp"
#include "ethercat_sdk_master/EthercatMasterConfiguration.hpp"

#include <soem_interface_rsl/EthercatBusBase.hpp>

#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace ecat_master {

/*!
 * Ethercat Master Class.
 * Offers a simple API to:
 * - Attach devices of type EthercatDevice that shall be managed.
 * - Startup the EtherCAT communication and configure the attached devices
 * - Update the communication
 * - Shutdown the communication
 */
class EthercatMaster {
 public:
  typedef std::shared_ptr<EthercatMaster> SharedPtr;

 public:
  EthercatMaster() = default;

  ~EthercatMaster();

  /*!
   * Initialize the soem_interface_rsl::EthercatBusBase bus_ object.
   */
  void createEthercatBus();

  /*!
   * Attach an EtherCAT device.
   * @param[in] device std::shared_ptr to object derive from ecat_master::EthercatDevice
   * @return true if a device of the given name does not yet exist
   */
  bool attachDevice(EthercatDevice::SharedPtr device);

  /*!
   * Start the EtherCAT communication.
   * The startup() method of each attached EtherCAT device is called.
   * The devices are then set into the SAFE_OPERATIONAL EtherCAT state.
   * @param[in] abortFlag allows the abortion of the startup process, since it is blocking till all the slaves are found. (with a hardcoded
   * timeout)
   * @return true if successful.
   */
  bool startup(std::atomic<bool>& abortFlag);
  bool startup();

  /*!
   * Activates the Bus by setting all Slaves into OPERATIONAL State
   * Note: in EtherCAT OPERATIONAL State the EtherCAT SM Watchdog is active - if PDO communication is not established within the Watchdogs
   * time (usually around 100ms), then a Sync manager watchdog is triggered. (AlStatusCode 0x001b)
   *@return true if successful.
   */

  bool activate();

  /*!
   * Deactivates the Bus by setting all Slaves into SAFE_OP State, blocks until state reached for a slaves on the bus.
   * Call only required in special cases e.g. stopping the PDO loop and restarting it.
   * Note: in EtherCAT SAFE_OP Readings of the devices are available, but outputs e.g commands are not set (e.g. on a drive), therefore
   * device is in safe state. PDO communication can continue as in activated mode. Might trigger state transitions on Special Slave State
   *machine (e.g. CiA402).
   *@return true if successful.
   */

  bool deactivate();

  /*!
   * Update the PDO communication.
   * Propagate the EtherCAT frame(s) through the network.
   * The caller calls it at a constant rate and handles the timing.
   */
  void update();

  /*!
   * Shutdown the communication.
   * EtherCAT communication is not possible after calling shutdown.
   * Note: This releases the bus resources!! any later call to the bus via devices will segfault! all slaves and threads needs to be
   * properly shutdown/joined before calling this!
   */
  void shutdown();

  /*!
   * Call preShutdown() of every attached device with the bus in SAFE-OP.
   * The device hooks use synchronous SDOs, which the bus refuses in OP, so
   * they run after the transition. Call this once the cyclic update loop has
   * stopped; a device that needs the cyclic frame for its de-energize stages
   * that over PDO beforehand (see Maxon::setDriveStateViaPdo).
   * @param setIntoSafeOP take the bus to SAFE-OP here (same as deactivate());
   * false when the caller already did.
   */
  void preShutdown(bool setIntoSafeOP = false);

  /*!
   * Returns a raw pointer to the bus_ object.
   */
  soem_interface_rsl::EthercatBusBase* getBusPtr() { return bus_.get(); }

  // Configuration
 public:
  /*!
   * Load a configuration.
   * @param[in] configuration EthercatMasterConfiguration.
   */
  void loadEthercatMasterConfiguration(const EthercatMasterConfiguration& configuration);

  /*!
   * Return the active configuration.
   * @return configuration_
   */
  EthercatMasterConfiguration getConfiguration();

 protected:
  std::unique_ptr<soem_interface_rsl::EthercatBusBase> bus_{nullptr};
  std::vector<EthercatDevice::SharedPtr> devices_;
  EthercatMasterConfiguration configuration_{};

 protected:
  bool deviceExists(const std::string& name);
};
}  // namespace ecat_master
