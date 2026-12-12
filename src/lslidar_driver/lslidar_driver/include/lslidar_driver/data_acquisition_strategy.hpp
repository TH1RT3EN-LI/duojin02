/*
 * File:        data_acquisition_strategy.hpp
 * Description: Define the serial packet acquisition interface for the lidar driver.
 *
 * Author:      litianshun
 * Email:       litianshun.cn@gmail.com
 * Copyright:   Copyright (c) 2026 litianshun
 *
 * All rights reserved.
 *
 * The attribution above covers local changes only.
 */

// Copyright 2022 LeiShen Intelligent Authors.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>
#include "lslidar_driver/lsiosr.hpp"

namespace lslidar_driver {

class DataAcquisitionStrategy {
public:
  virtual ~DataAcquisitionStrategy() = default;
  virtual int getPacket(Packet &packet) = 0;
};

class SerialStrategy : public DataAcquisitionStrategy {
public:
  explicit SerialStrategy(std::shared_ptr<LSIOSR> serial) : serial_(std::move(serial)) {}

  int getPacket(Packet &packet) override {
    return serial_->getSerialData(packet);
  }

private:
  std::shared_ptr<LSIOSR> serial_;
};

}
