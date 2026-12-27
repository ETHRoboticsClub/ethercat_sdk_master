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

#include "ethercat_sdk_master/EthercatMaster.hpp"
#include "message_logger/message_logger.hpp"

namespace ecat_master {

void EthercatMaster::loadEthercatMasterConfiguration(const EthercatMasterConfiguration& configuration) {
  devices_.clear();
  configuration_ = configuration;
  createEthercatBus();
}

EthercatMasterConfiguration EthercatMaster::getConfiguration() {
  return configuration_;
}

void EthercatMaster::createEthercatBus() {
  if (configuration_.transportFactory) {
    bus_ = std::make_unique<soem_interface_rsl::EthercatBusBase>(configuration_.transportFactory());
    return;
  }
  bus_ = std::make_unique<soem_interface_rsl::EthercatBusBase>(configuration_.networkInterface);
}

bool EthercatMaster::attachDevice(EthercatDevice::SharedPtr device) {
  if (deviceExists(device->getName())) {
    MELO_ERROR_STREAM("Cannot attach device with name '" << device->getName() << "' because it already exists.");
    return false;
  }
  bus_->addSlave(device);
  device->setEthercatBusBasePointer(bus_.get());
  device->setTimeStep(configuration_.timeStep);
  devices_.push_back(device);
  MELO_DEBUG_STREAM("Attached device '" << device->getName() << "' to address " << device->getAddress());
  return true;
}

bool EthercatMaster::startup(std::atomic<bool>& abortFlag) {
  bool success = true;

  success &= bus_->startup(abortFlag, configuration_.pdoSizeCheck, configuration_.slaveDiscoverRetries);
  if (!success) {
    return false;
  }

  for (const auto& device : devices_) {
    if (!bus_->waitForState(soem_interface_rsl::ETHERCAT_SM_STATE::SAFE_OP, device->getAddress(), 50)) {
      MELO_ERROR_STREAM("[EthercatMaster::" << bus_->getName() << "] not in SAFE_OP after startup!");
    }
  }

  if (!success) MELO_ERROR("[ethercat_sdk_master:EthercatMaster::startup] Startup not successful.");
  return success;
}

bool EthercatMaster::startup() {
  std::atomic<bool> tmpFlag{false};
  return startup(tmpFlag);
}

bool EthercatMaster::activate() {
  bool success = true;

  bus_->setState(soem_interface_rsl::ETHERCAT_SM_STATE::OPERATIONAL);
  success &= bus_->waitForState(soem_interface_rsl::ETHERCAT_SM_STATE::OPERATIONAL, 0, 0);

  return success;
}

bool EthercatMaster::deactivate() {
  // Every answering slave to SAFE-OP; a slave off the bus is reported and skipped,
  // so a dead drive cannot hold the cyclic loop's exit (see the bus contract).
  return bus_->setStateSkippingSilent(soem_interface_rsl::ETHERCAT_SM_STATE::SAFE_OP);
}

void EthercatMaster::update() {
  bus_->updateWrite();
  bus_->updateRead();
}

void EthercatMaster::shutdown() {
  if (bus_) {
    bus_->setState(soem_interface_rsl::ETHERCAT_SM_STATE::INIT);
    bus_->shutdown();
  }
  bus_.reset(nullptr);
}

void EthercatMaster::preShutdown(bool setIntoSafeOP) {
  if (!bus_) return;  // already shut down
  if (setIntoSafeOP) {
    // Before the device hooks: the bus refuses synchronous SDOs in OP, and
    // no cyclic frame runs afterwards, so no slave watchdog trips.
    deactivate();
  }
  for (auto& device : devices_) {
    if (device) device->preShutdown();
  }
}

EthercatMaster::~EthercatMaster() {
  // make sure that the bus is shutdown.
  shutdown();
}

bool EthercatMaster::deviceExists(const std::string& name) {
  for (const auto& device : devices_) {
    if (device->getName() == name) {
      return true;
    }
  }
  return false;
}

}  // namespace ecat_master
