// livox_net: read or set a Livox Mid-360 / Mid-360S lidar's network settings (Livox-SDK2).
//   livox_net info <host_ip>                      print the lidar's IP and host destinations
//   livox_net set  <host_ip> <new_lidar_ip> <new_host_ip>
//        sets the state, point cloud and IMU destinations to <new_host_ip>, then the lidar's own
//        address to <new_lidar_ip>/24 (gateway <new_host_ip>), then reboots the lidar.
// <host_ip> is this computer's address on the lidar's current subnet (the SDK binds to it).
// Talks only to the lidar on the wired port; nothing here touches the flight controller.
#include "livox_lidar_api.h"
#include "livox_lidar_def.h"
#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <unistd.h>

static std::atomic<bool> g_done{false};
static std::atomic<int> g_rc{1};
static std::atomic<bool> g_started{false};
static std::string g_mode, g_lidar_ip, g_host_ip;

static void ip_port(const char* label, const uint8_t* v) {
  uint16_t hp, lp; memcpy(&hp, v + 4, 2); memcpy(&lp, v + 6, 2);
  printf("  %-12s %u.%u.%u.%u  host port %u  lidar port %u\n", label, v[0], v[1], v[2], v[3], hp, lp);
}


static bool ok(const char* what, livox_status st, LivoxLidarAsyncControlResponse* r) {
  bool good = st == kLivoxLidarStatusSuccess && r && r->ret_code == 0 && r->error_key == 0;
  printf("%s: %s (status %d ret %d key %d)\n", what, good ? "ok" : "REFUSED", st, r ? r->ret_code : -1, r ? r->error_key : -1);
  if (!good) g_done = true;
  return good;
}

static void on_reboot(livox_status st, uint32_t, LivoxLidarRebootResponse* r, void*) {
  printf("reboot: %s\n", st == kLivoxLidarStatusSuccess && r && r->ret_code == 0 ? "ok" : "failed");
  g_rc = (st == kLivoxLidarStatusSuccess && r && r->ret_code == 0) ? 0 : 1; g_done = true;
}
static void on_ip(livox_status st, uint32_t h, LivoxLidarAsyncControlResponse* r, void*) {
  if (ok(("lidar ip -> " + g_lidar_ip + "/24").c_str(), st, r)) LivoxLidarRequestReboot(h, on_reboot, nullptr);
}
static void on_imu(livox_status st, uint32_t h, LivoxLidarAsyncControlResponse* r, void*) {
  if (!ok("imu host", st, r)) return;
  LivoxLidarIpInfo ip{}; strncpy(ip.ip_addr, g_lidar_ip.c_str(), 15); strncpy(ip.net_mask, "255.255.255.0", 15);
  strncpy(ip.gw_addr, g_host_ip.c_str(), 15);
  SetLivoxLidarIp(h, &ip, on_ip, nullptr);
}
static void on_points(livox_status st, uint32_t h, LivoxLidarAsyncControlResponse* r, void*) {
  if (!ok("points host", st, r)) return;
  HostImuDataIPInfo c{}; strncpy(c.host_ip_addr, g_host_ip.c_str(), 15); c.host_imu_data_port = 56401; c.lidar_imu_data_port = 56400;
  SetLivoxLidarImuDataHostIPCfg(h, &c, on_imu, nullptr);
}
static void on_state(livox_status st, uint32_t h, LivoxLidarAsyncControlResponse* r, void*) {
  if (!ok("state host", st, r)) return;
  HostPointIPInfo c{}; strncpy(c.host_ip_addr, g_host_ip.c_str(), 15); c.host_point_data_port = 56301; c.lidar_point_data_port = 56300;
  SetLivoxLidarPointDataHostIPCfg(h, &c, on_points, nullptr);
}

static void on_push(const uint32_t, const uint8_t, const char* info, void*) {
  if (g_mode != "info" || !info || g_done) return;
  printf("%s\n", info);                   // JSON from the SDK: the lidar's own state, IP and host settings
  g_rc = 0; g_done = true;
}

static void on_online(uint32_t h, const LivoxLidarInfo* info, void*) {
  if (!info || g_started.exchange(true)) return;
  in_addr a; a.s_addr = h;
  printf("lidar online: %s  sn %.16s  type %u%s\n", inet_ntoa(a), info->sn, info->dev_type,
         info->dev_type == kLivoxLidarTypeMid360s ? " (Mid-360S)" : info->dev_type == kLivoxLidarTypeMid360 ? " (Mid-360)" : "");
  if (g_mode == "info") return;           // the lidar's pushed status (about 1 Hz) is printed in on_push
  HostStateInfoIpInfo c{}; strncpy(c.host_ip_addr, g_host_ip.c_str(), 15); c.host_state_info_port = 56201; c.lidar_state_info_port = 56200;
  SetLivoxLidarStateInfoHostIPCfg(h, &c, on_state, nullptr);
}

int main(int argc, char** argv) {
  if (argc < 3 || (std::string(argv[1]) == "set" && argc != 5) || (std::string(argv[1]) != "set" && std::string(argv[1]) != "info")) {
    fprintf(stderr, "usage: %s info <host_ip> | set <host_ip> <new_lidar_ip> <new_host_ip>\n", argv[0]); return 2;
  }
  g_mode = argv[1];
  if (g_mode == "set") { g_lidar_ip = argv[3]; g_host_ip = argv[4]; }
  char path[] = "/tmp/livox_net_XXXXXX.json";
  int fd = mkstemps(path, 5);
  if (fd < 0) { perror("mkstemps"); return 1; }
  std::string ports = "\"lidar_net_info\":{\"cmd_data_port\":56100,\"push_msg_port\":56200,\"point_data_port\":56300,"
      "\"imu_data_port\":56400,\"log_data_port\":56500},\"host_net_info\":[{\"host_ip\":\"" + std::string(argv[2]) +
      "\",\"cmd_data_port\":56101,\"push_msg_port\":56201,\"point_data_port\":56301,\"imu_data_port\":56401,\"log_data_port\":56501}]";
  std::string cfg = "{\"MID360\":{" + ports + "},\"Mid360s\":{" + ports + "}}";
  if (write(fd, cfg.data(), cfg.size()) != (ssize_t)cfg.size()) { perror("write"); return 1; }
  close(fd);
  DisableLivoxSdkConsoleLogger();
  if (!LivoxLidarSdkInit(path)) { fprintf(stderr, "Livox SDK init failed (is %s on this computer?)\n", argv[2]); unlink(path); return 1; }
  SetLivoxLidarInfoChangeCallback(on_online, nullptr);
  SetLivoxLidarInfoCallback(on_push, nullptr);
  for (int i = 0; i < 200 && !g_done; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!g_started && g_rc != 0) printf("no lidar found within 20 s\n");
  LivoxLidarSdkUninit();
  unlink(path);
  return g_rc;
}
