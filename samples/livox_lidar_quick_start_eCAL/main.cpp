//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

#include "livox_lidar_def.h"
#include "livox_lidar_api.h"

#ifdef _WIN32
#include <winsock2.h>
#else
#include <unistd.h>
#include <arpa/inet.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <thread>
#include <chrono>
#include <iostream>

#define eCAL_ON
#ifdef eCAL_ON
// eCAL
#include <ecal/ecal.h>
#include <ecal/msg/protobuf/publisher.h>
// proto i/o
#include "PointCloudHandler.h"            // handler pointcloud2 (ROS, HRL)
#include "pointcloud/hndl_foxcloud.hpp"   // handler foxglove pointcloud
#include "imu.pb.h"                       // IMU: accel + gyro

eCAL::protobuf::CPublisher<pcl::PointCloud2> publisher_pcl2;
eCAL::protobuf::CPublisher<foxglove::PointCloud> publisher_foxcloud;
<<<<<<< HEAD
=======
//eCAL::protobuf::CPublisher<foxglove::FrameTransform> publisher_imu;
>>>>>>> cdd3b0b9fba9cca2c138c30ac22f05af43f8d4b7
eCAL::protobuf::CPublisher<spacejump::Imu> publisher_imu;

// (1) points from sensor
int n_eth_point_packets = 0;
std::vector<float> pts;
int64_t ts_frame; // points of first packet in frame
std::chrono::duration<double> dts_frame;
int frame_cnt = 0;

// (2) IMU from sensor
int imu_cnt = 0;


void init_eCAL(int argc, char** argv) {
  // Initialize eCAL
  eCAL::Initialize(argc, argv, "Livox Mid360");
  // create publisher
  publisher_pcl2 = eCAL::protobuf::CPublisher<pcl::PointCloud2>("meta_pcl");
  publisher_foxcloud = eCAL::protobuf::CPublisher<foxglove::PointCloud>("lidar/points"); // 2do: mid360 topic?
<<<<<<< HEAD
=======
//  publisher_imu = eCAL::protobuf::CPublisher<foxglove::FrameTransform>("lidar/imu");
>>>>>>> cdd3b0b9fba9cca2c138c30ac22f05af43f8d4b7
  publisher_imu = eCAL::protobuf::CPublisher<spacejump::Imu>("lidar/imu");

  printf("Ecal publisher created\n");
  // set eCAL state to healthy (--> eCAL Monitor)
  eCAL::Process::SetState(proc_sev_healthy, proc_sev_level1, "mid360 eCAL publishers initialized");
}

// mid360 uint8_t timestamp[8] to int64_t
int64_t timestamp_from_bytes_le(const uint8_t bytes[8]) {
  int64_t value = 0;
  for (int i = 0; i < 8; i++) {
    value |= ((int64_t)bytes[i] << (8 * i));
  }
  return value;
}

// compute difference in nanos to first point in frame/pointcloud
int64_t nanos_from_framestart(int64_t ts_packet) {
  int64_t nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(ts_packet)).count();
  std::chrono::duration<double> dts_packet(ts_packet);
  int64_t dt_nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(dts_packet-dts_frame).count();
  return dt_nanos;
}

void accumulate_packets(const LivoxLidarEthernetPacket* data, int64_t ts_packet) {
  // new frame?
  if (n_eth_point_packets==0) {
    // set frame/pointcloud timestamp
    ts_frame = ts_packet;
    dts_frame = std::chrono::duration<double>(ts_frame);
  }  

  // compute ts for current packet points = difference in nanos to first point in frame/pointcloud
  int64_t dt_nanos = nanos_from_framestart(ts_packet);

  LivoxLidarCartesianHighRawPoint* p_point_data = (LivoxLidarCartesianHighRawPoint*)data->data;
  for (uint32_t i = 0; i < data->dot_num; i++)
  {
    pts.emplace_back((float)p_point_data[i].x / 1000.0f); // [mm] to [m]
    pts.emplace_back((float)p_point_data[i].y / 1000.0f);
    pts.emplace_back((float)p_point_data[i].z / 1000.0f);
    pts.emplace_back(p_point_data[i].reflectivity);       //   0..150 lambertian
                                                          // 151..255 retro
    // 2do Tag = point confidence level
    pts.emplace_back((float)dt_nanos);                    // uint32
  }
}

void publish_pointloud2(eCAL::protobuf::CPublisher<pcl::PointCloud2>& publisher_pcl2) {
  // Create a protobuf message object
  pcl::PointCloud2 mid360_pointcloud;

  // fill the protobuf message object
  setPointCloud(&mid360_pointcloud, { "x","y","z","intensity","timestamp" }, pts);  // 2do: have individual field types
                                                                                    // 2do: publish Tag

  // ----------------------------------------------------------------------
  // set frame header, not eCAL time, but timestamp of first point in frame
  // ----------------------------------------------------------------------
  int64_t total_nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(dts_frame).count();
  int64_t seconds = total_nanos / 1'000'000'000;
  int64_t nanos = total_nanos % 1'000'000'000;
  mid360_pointcloud.mutable_header()->mutable_stamp()->set_secs(seconds);
  mid360_pointcloud.mutable_header()->mutable_stamp()->set_nsecs(nanos);
  mid360_pointcloud.mutable_header()->set_frame_id("mid360");
  mid360_pointcloud.mutable_header()->set_seq(frame_cnt);

  // Send the message
  publisher_pcl2.Send(mid360_pointcloud);
  printf("mid360 pointcloud2 published\n");
};

void publish_foxcloud(eCAL::protobuf::CPublisher<foxglove::PointCloud>& pub) {
  // Create a protobuf message object
  foxglove::PointCloud pcl_fox_mid360;

  // fill the protobuf message object
  fox::setPointCloud(&pcl_fox_mid360, { "x","y","z","intensity","timestamp" }, pts);  // 2do: have individual field types
                                                                                      // 2do: publish Tag

  // ----------------------------------------------------------------------
  // set frame header, not eCAL time, but timestamp of first point in frame
  // ----------------------------------------------------------------------
  int64_t total_nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(dts_frame).count();
  int64_t seconds = total_nanos / 1'000'000'000;
  int64_t nanos = total_nanos % 1'000'000'000;
  pcl_fox_mid360.mutable_timestamp()->set_seconds(seconds);
  pcl_fox_mid360.mutable_timestamp()->set_nanos(nanos);
  pcl_fox_mid360.set_frame_id("mid360");
// no frame counter in foxglove::pointcloud

  // Send the message
  pub.Send(pcl_fox_mid360);
  std::string info = "mid360 frame " + std::to_string(frame_cnt) + " published (foxgl.pcl)";
  eCAL::Process::SetState(proc_sev_healthy, proc_sev_level1, info.c_str());
};
#endif // eCAL_ON

void PointCloudCallback(uint32_t handle, const uint8_t dev_type, LivoxLidarEthernetPacket* data, void* client_data) {
  if (data == nullptr) {
    return;
  }
  printf("point cloud handle: %u, data_num: %d, data_type: %d, length: %d, frame_counter: %d\n",
      handle, data->dot_num, data->data_type, data->length, data->frame_cnt);
/*  if (data->data_type == kLivoxLidarCartesianCoordinateHighData) {
    LivoxLidarCartesianHighRawPoint *p_point_data = (LivoxLidarCartesianHighRawPoint *)data->data;
    for (uint32_t i = 0; i < data->dot_num; i++) {
      p_point_data[i].x;
      p_point_data[i].y;
      p_point_data[i].z;
      p_point_data[i].reflectivity;
    }
*/

#ifdef eCAL_ON
  int64_t ts_packet = timestamp_from_bytes_le(data->timestamp);
  accumulate_packets(data, ts_packet);
  n_eth_point_packets++;

  if (n_eth_point_packets == 200) { // all packets collected -> publish pointcloud
//    publish_pointloud2(publisher_pcl2);
    publish_foxcloud(publisher_foxcloud);

    int64_t dt_nanos = nanos_from_framestart(ts_packet);
    float ms = dt_nanos / 1000000;
    std::cout << "frame-span = " << ms << " [ms]." << std::endl;
    frame_cnt++;

    // reset frame/pointcloud
    pts.clear();
    n_eth_point_packets = 0;
  }
#endif
/*  }
  else if (data->data_type == kLivoxLidarCartesianCoordinateLowData) {
    LivoxLidarCartesianLowRawPoint *p_point_data = (LivoxLidarCartesianLowRawPoint *)data->data;
  } else if (data->data_type == kLivoxLidarSphericalCoordinateData) {
    LivoxLidarSpherPoint* p_point_data = (LivoxLidarSpherPoint *)data->data;
  }
*/
}

#ifdef eCAL_ON
<<<<<<< HEAD
void publish_imu(eCAL::protobuf::CPublisher<spacejump::Imu>& pub, LivoxLidarEthernetPacket* data) {
=======
//void publish_imu_tf(eCAL::protobuf::CPublisher<foxglove::FrameTransform>& pub, LivoxLidarEthernetPacket* data) {
void publish_imu_tf(eCAL::protobuf::CPublisher<spacejump::Imu>& pub, LivoxLidarEthernetPacket* data) {
>>>>>>> cdd3b0b9fba9cca2c138c30ac22f05af43f8d4b7
  // Create a protobuf message object
  spacejump::Imu msg;

  int64_t ts_packet = timestamp_from_bytes_le(data->timestamp);
  std::chrono::duration<double> dts_packet(ts_packet);

  LivoxLidarImuRawPoint* p_imu = (LivoxLidarImuRawPoint*)data->data;

  msg.mutable_linear_acceleration()->set_x(p_imu->acc_x);
  msg.mutable_linear_acceleration()->set_y(p_imu->acc_y);
  msg.mutable_linear_acceleration()->set_z(p_imu->acc_z);
  msg.mutable_angular_velocity()->set_x(p_imu->gyro_x);
  msg.mutable_angular_velocity()->set_y(p_imu->gyro_y);
  msg.mutable_angular_velocity()->set_z(p_imu->gyro_z);

  // ----------------------------------------------------------------------
  // set frame header, not eCAL time, but timestamp of first point in frame
  // ----------------------------------------------------------------------
  int64_t total_nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(dts_packet).count();
  int64_t seconds = total_nanos / 1'000'000'000;
  int64_t nanos = total_nanos % 1'000'000'000;
  msg.mutable_timestamp()->set_seconds(seconds);
  msg.mutable_timestamp()->set_nanos(nanos);

  imu_cnt++;
  // Send the message
  pub.Send(msg);
<<<<<<< HEAD
  std::string info = "mid360 imu msg " + std::to_string(imu_cnt) + " published (spacejump.imu)";
=======
  std::string info = "mid360 imu " + std::to_string(imu_cnt) + " published (spacejump.imu)";
>>>>>>> cdd3b0b9fba9cca2c138c30ac22f05af43f8d4b7
  eCAL::Process::SetState(proc_sev_healthy, proc_sev_level1, info.c_str());
};
#endif // eCAL_ON

void ImuDataCallback(uint32_t handle, const uint8_t dev_type,  LivoxLidarEthernetPacket* data, void* client_data) {
  if (data == nullptr) {
    return;
  } 
  printf("Imu data callback handle:%u, data_num:%u, data_type:%u, length:%u, frame_counter:%u.\n",
      handle, data->dot_num, data->data_type, data->length, data->frame_cnt);

  publish_imu(publisher_imu, data);
}

// void OnLidarSetIpCallback(livox_vehicle_status status, uint32_t handle, uint8_t ret_code, void*) {
//   if (status == kVehicleStatusSuccess) {
//     printf("lidar set ip slot: %d, ret_code: %d\n",
//       slot, ret_code);
//   } else if (status == kVehicleStatusTimeout) {
//     printf("lidar set ip number timeout\n");
//   }
// }

void WorkModeCallback(livox_status status, uint32_t handle,LivoxLidarAsyncControlResponse *response, void *client_data) {
  if (response == nullptr) {
    return;
  }
  printf("WorkModeCallack, status:%u, handle:%u, ret_code:%u, error_key:%u",
      status, handle, response->ret_code, response->error_key);

}

void RebootCallback(livox_status status, uint32_t handle, LivoxLidarRebootResponse* response, void* client_data) {
  if (response == nullptr) {
    return;
  }
  printf("RebootCallback, status:%u, handle:%u, ret_code:%u",
      status, handle, response->ret_code);
}

void SetIpInfoCallback(livox_status status, uint32_t handle, LivoxLidarAsyncControlResponse *response, void *client_data) {
  if (response == nullptr) {
    return;
  }
  printf("LivoxLidarIpInfoCallback, status:%u, handle:%u, ret_code:%u, error_key:%u",
      status, handle, response->ret_code, response->error_key);

  if (response->ret_code == 0 && response->error_key == 0) {
    LivoxLidarRequestReboot(handle, RebootCallback, nullptr);
  }
}

void QueryInternalInfoCallback(livox_status status, uint32_t handle, 
    LivoxLidarDiagInternalInfoResponse* response, void* client_data) {
  if (status != kLivoxLidarStatusSuccess) {
    printf("Query lidar internal info failed.\n");
    QueryLivoxLidarInternalInfo(handle, QueryInternalInfoCallback, nullptr);
    return;
  }

  if (response == nullptr) {
    return;
  }

  uint8_t host_point_ipaddr[4] {0};
  uint16_t host_point_port = 0;
  uint16_t lidar_point_port = 0;

  uint8_t host_imu_ipaddr[4] {0};
  uint16_t host_imu_data_port = 0;
  uint16_t lidar_imu_data_port = 0;

  uint16_t off = 0;
  for (uint8_t i = 0; i < response->param_num; ++i) {
    LivoxLidarKeyValueParam* kv = (LivoxLidarKeyValueParam*)&response->data[off];
    if (kv->key == kKeyLidarPointDataHostIpCfg) {
      memcpy(host_point_ipaddr, &(kv->value[0]), sizeof(uint8_t) * 4);
      memcpy(&(host_point_port), &(kv->value[4]), sizeof(uint16_t));
      memcpy(&(lidar_point_port), &(kv->value[6]), sizeof(uint16_t));
    } else if (kv->key == kKeyLidarImuHostIpCfg) {
      memcpy(host_imu_ipaddr, &(kv->value[0]), sizeof(uint8_t) * 4);
      memcpy(&(host_imu_data_port), &(kv->value[4]), sizeof(uint16_t));
      memcpy(&(lidar_imu_data_port), &(kv->value[6]), sizeof(uint16_t));
    }
    off += sizeof(uint16_t) * 2;
    off += kv->length;
  }

  printf("Host point cloud ip addr:%u.%u.%u.%u, host point cloud port:%u, lidar point cloud port:%u.\n",
      host_point_ipaddr[0], host_point_ipaddr[1], host_point_ipaddr[2], host_point_ipaddr[3], host_point_port, lidar_point_port);

  printf("Host imu ip addr:%u.%u.%u.%u, host imu port:%u, lidar imu port:%u.\n",
    host_imu_ipaddr[0], host_imu_ipaddr[1], host_imu_ipaddr[2], host_imu_ipaddr[3], host_imu_data_port, lidar_imu_data_port);

}

void LidarInfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info, void* client_data) {
  if (info == nullptr) {
    printf("lidar info change callback failed, the info is nullptr.\n");
    return;
  } 
  printf("LidarInfoChangeCallback Lidar handle: %u SN: %s\n", handle, info->sn);
  
  // set the work mode to kLivoxLidarNormal, namely start the lidar
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeCallback, nullptr);

  QueryLivoxLidarInternalInfo(handle, QueryInternalInfoCallback, nullptr);

  // LivoxLidarIpInfo lidar_ip_info;
  // strcpy(lidar_ip_info.ip_addr, "192.168.1.10");
  // strcpy(lidar_ip_info.net_mask, "255.255.255.0");
  // strcpy(lidar_ip_info.gw_addr, "192.168.1.1");
  // SetLivoxLidarLidarIp(handle, &lidar_ip_info, SetIpInfoCallback, nullptr);
}

void LivoxLidarPushMsgCallback(const uint32_t handle, const uint8_t dev_type, const char* info, void* client_data) {
  struct in_addr tmp_addr;
  tmp_addr.s_addr = handle;  
  std::cout << "handle: " << handle << ", ip: " << inet_ntoa(tmp_addr) << ", push msg info: " << std::endl;
  std::cout << info << std::endl;
  return;
}

int main(int argc, char *argv[]) {
  if (argc != 2) {
    printf("Params Invalid, must input config path.\n");
    return -1;
  }
  const std::string path = argv[1];

#ifdef eCAL_ON
  init_eCAL(argc, argv);
#endif

  // REQUIRED, to init Livox SDK2
  if (!LivoxLidarSdkInit(path.c_str())) {
    printf("Livox Init Failed\n");
    LivoxLidarSdkUninit();
    return -1;
  }
  
  // REQUIRED, to get point cloud data via 'PointCloudCallback'
  SetLivoxLidarPointCloudCallBack(PointCloudCallback, nullptr);
  
  // OPTIONAL, to get imu data via 'ImuDataCallback'
  // some lidar types DO NOT contain an imu component
  SetLivoxLidarImuDataCallback(ImuDataCallback, nullptr);
  
  SetLivoxLidarInfoCallback(LivoxLidarPushMsgCallback, nullptr);
  
  // REQUIRED, to get a handle to targeted lidar and set its work mode to NORMAL
  SetLivoxLidarInfoChangeCallback(LidarInfoChangeCallback, nullptr);

#ifdef WIN32
  Sleep(300000);
#else
  sleep(300);
#endif
  LivoxLidarSdkUninit();

#ifdef eCAL_ON
  eCAL::Finalize(); // finalize eCAL API
#endif

  printf("Livox Quick Start Demo End!\n");
  return 0;
}
