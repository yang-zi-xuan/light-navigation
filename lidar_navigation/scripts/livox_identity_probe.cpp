#include <livox_lidar_api.h>
#include <cstdio>
#include <thread>
#include <chrono>
void info(uint32_t handle,const LivoxLidarInfo* data,void*) {
 printf("DEVICE type=%u sn=%s ip=%s handle=%u\n",data->dev_type,data->sn,data->lidar_ip,handle);fflush(stdout);
}
int main(){LivoxLidarSdkVer v;GetLivoxLidarSdkVer(&v);printf("SDK %d.%d.%d\n",v.major,v.minor,v.patch);
 if(!LivoxLidarSdkInit(nullptr,"192.168.123.164")){puts("INIT_FAIL");return 1;}
 SetLivoxLidarInfoChangeCallback(info,nullptr);
 LivoxLidarSdkStart();std::this_thread::sleep_for(std::chrono::seconds(8));LivoxLidarSdkUninit();}
