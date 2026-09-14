#include "livox_lidar_def.h"
#include "livox_lidar_api.h"

#ifdef WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <set>
#include <atomic>
#include <thread>
#include <chrono>
#include <iostream>
#include <fstream>
#include <vector>
#include <nlohmann/json.hpp>
#include <ifaddrs.h>
#include <arpa/inet.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <net/if.h>
// #include <ros/package.h>
#include <tinyxml2.h>
#include <list>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"

static std::set<std::string> lidar_ip;
static nlohmann::json host_net_info;
static std::string device_config_key;
static std::atomic<bool> start_write_(false);

struct NetworkInterfaceCandidate
{
    std::string name;
    std::string ip;
    unsigned int flags = 0;
};

bool startsWith(const std::string& value, const std::string& prefix)
{
    return value.rfind(prefix, 0) == 0;
}

bool isLivoxSubnetIP(const std::string& ip)
{
    return startsWith(ip, "192.168.1.");
}

bool isBetterHostInterface(const NetworkInterfaceCandidate& lhs,
                           const NetworkInterfaceCandidate& rhs)
{
    const bool lhs_running = (lhs.flags & IFF_UP) && (lhs.flags & IFF_RUNNING);
    const bool rhs_running = (rhs.flags & IFF_UP) && (rhs.flags & IFF_RUNNING);
    if (lhs_running != rhs_running) {
        return lhs_running;
    }

    const bool lhs_livox_subnet = isLivoxSubnetIP(lhs.ip);
    const bool rhs_livox_subnet = isLivoxSubnetIP(rhs.ip);
    if (lhs_livox_subnet != rhs_livox_subnet) {
        return lhs_livox_subnet;
    }

    return lhs.name < rhs.name;
}

std::string xmlGetAttribute(tinyxml2::XMLElement* E,std::string name)
{
    std::string output;
    if(E->Attribute(name.c_str()) != nullptr)
    {
        output = E->Attribute(name.c_str());
    }
    return output;
}

void updateLaunch(std::string path)
{
    using namespace tinyxml2;
    XMLDocument doc;
    if (doc.LoadFile(path.c_str()) != XML_SUCCESS) {
        std::cerr << "Error loading file: " << doc.ErrorIDToName(doc.ErrorID()) << std::endl;
        return ;
    }

    bool found = false;
    XMLElement* index = doc.FirstChildElement();
    std::list<XMLElement*> rope_ladder;
    rope_ladder.push_front(index);
    while(index != nullptr)
    {
//        sleep(1);
//        usleep(500000);
//        std::cout << index->Name() << std::endl;
        if(found)
        {
            break;
        }

        std::string arg_name = xmlGetAttribute(index,"name");
        std::string arg_value = xmlGetAttribute(index,"value");
//        printf("name:%s,value:%s\n",arg_name.c_str(),arg_value.c_str());

        if(arg_name == "specified_topic")
        {
            std::cout << "found it !!" << std::endl;
            std::string value;
            for(auto ip : lidar_ip)
            {
                std::replace(ip.begin(),ip.end(),'.','_');
                value+="/livox/lidar_"+ip+"_ring ";
            }
            if(!value.empty())
            {
                index->SetAttribute("value",value.c_str());
            }
            found = true;
        }

        if(index->FirstChildElement() != nullptr)
        {
//            std::cout << "into!!!!!!!!!" << std::endl;
//            slope = index;
            rope_ladder.push_front(index);
            index = index->FirstChildElement();
        }
        else if(index->NextSiblingElement() != nullptr)
        {
            index = index->NextSiblingElement();
//            std::cout << "next!!!!!!!!!" << std::endl;
        }
        else
        {
            index = rope_ladder.front();
            rope_ladder.pop_front();
            index = index->NextSiblingElement();
        }
    }

    doc.SaveFile(path.c_str());

//    doc.Print();
}

std::string getHostIP()
{
  const char* interface_env = std::getenv("LIVOX_NETWORK_INTERFACE");
  const bool use_exact_interface = interface_env != nullptr && interface_env[0] != '\0';
  const std::string interface_selector = use_exact_interface ? interface_env : "enp5";

  struct ifaddrs *ifa = nullptr, *if_list = nullptr;
  if (getifaddrs(&if_list) < 0)
  {
    perror("getifaddrs");
    return "";
  }

  std::vector<NetworkInterfaceCandidate> candidates;
  for (ifa = if_list; ifa != nullptr; ifa = ifa->ifa_next)
  {
    if (ifa->ifa_addr == nullptr || ifa->ifa_addr->sa_family != AF_INET) {
      continue;
    }

    const std::string candidate_name = ifa->ifa_name;
    const bool name_matches = use_exact_interface
        ? candidate_name == interface_selector
        : startsWith(candidate_name, interface_selector);
    if (!name_matches) {
      continue;
    }

    char address[INET_ADDRSTRLEN] = {};
    const auto* ipv4_address = reinterpret_cast<const sockaddr_in*>(ifa->ifa_addr);
    if (inet_ntop(AF_INET, &ipv4_address->sin_addr, address, sizeof(address)) != nullptr) {
      NetworkInterfaceCandidate candidate;
      candidate.name = candidate_name;
      candidate.ip = address;
      candidate.flags = ifa->ifa_flags;
      candidates.push_back(candidate);
    }
  }

  freeifaddrs(if_list);

  if (candidates.empty()) {
    std::cerr << "No active IPv4 network interface matched "
              << (use_exact_interface ? "name " : "prefix ") << interface_selector
              << ". Set LIVOX_NETWORK_INTERFACE to an exact interface name to override it."
              << std::endl;
    return "";
  }

  NetworkInterfaceCandidate selected;
  bool found_active_interface = false;
  for (const auto& candidate : candidates) {
    const bool is_active = (candidate.flags & IFF_UP) && (candidate.flags & IFF_RUNNING);
    if (!is_active) {
      continue;
    }

    if (!found_active_interface || isBetterHostInterface(candidate, selected)) {
      selected = candidate;
      found_active_interface = true;
    }
  }

  if (!found_active_interface) {
    std::cerr << "No active IPv4 network interface matched "
              << (use_exact_interface ? "name " : "prefix ") << interface_selector
              << ". Set LIVOX_NETWORK_INTERFACE to an exact interface name to override it."
              << std::endl;
    return "";
  }

  std::cout << "network_interface:" << selected.name << std::endl;
  return selected.ip;
}



void LidarInfoCallback(const uint32_t handle, const uint8_t dev_type, const char* info, void* client_data)
{
    if (start_write_.load()) {
        return;
    }

// std::cout << "RAW INFO: " << info << std::endl;

    nlohmann::json json_object;
    try {
        json_object = nlohmann::json::parse(info);
    } catch (const nlohmann::json::exception& ex) {
        std::cerr << "Invalid lidar info JSON: " << ex.what() << std::endl;
        return;
    }
    //  std::cout << json_string<< std::endl;

    if(!json_object.contains("lidar_ipcfg") || !json_object["lidar_ipcfg"].contains("lidar_ip") || 
       json_object["lidar_ipcfg"]["lidar_ip"].is_null() || !json_object["lidar_ipcfg"]["lidar_ip"].is_string())
    {
        std::cout << "Invalid lidar_ipcfg in callback" << std::endl;
        return;
    }

    std::string ip = json_object["lidar_ipcfg"]["lidar_ip"];
    std::cout << ip<< std::endl;

    const auto result = lidar_ip.insert(ip);
    if (result.second) {
        // A single valid callback is enough. SDK shutdown is performed by the
        // main thread, not from inside the SDK callback thread.
        start_write_.store(true);
    }

}

nlohmann::json updateHostIP(std::string path)
{
    nlohmann::json config;
    std::ifstream ifs(path);

    if(!ifs.is_open() || ifs.peek() == std::ifstream::traits_type::eof())
    {
        std::cerr << "Config file is empty or cannot be opened: " << path << std::endl;
        return nlohmann::json();
    }

    try {
        ifs >> config;
    } catch (const nlohmann::json::exception& ex) {
        std::cerr << "Failed to parse config file " << path << ": " << ex.what() << std::endl;
        return nlohmann::json();
    }
    ifs.close();

    if (config.contains("Mid360s")) {
        device_config_key = "Mid360s";
    } else if (config.contains("MID360")) {
        device_config_key = "MID360";
    } else {
        std::cout << "Invalid config structure: missing MID360 or Mid360s" << std::endl;
        return nlohmann::json();
    }

    if (!config[device_config_key].contains("host_net_info"))
    {
        std::cout << "Invalid config structure: missing " << device_config_key
                  << ".host_net_info" << std::endl;
        return nlohmann::json();
    }

    std::string new_ip = getHostIP();
    if (new_ip.empty()) {
        return nlohmann::json();
    }
    std::cout << "host_ip:" << new_ip << std::endl;

    auto& net_info = config[device_config_key]["host_net_info"];
    if (net_info.is_array()) {
        for (auto& entry : net_info) {
            if (entry.is_object()) {
                entry["host_ip"] = new_ip;
            }
        }
    } else if (net_info.is_object()) {
        for (auto it = net_info.begin(); it != net_info.end(); ++it) {
            if (it.key().find("ip") != std::string::npos) {
                *it = new_ip;
            }
        }
    } else {
        std::cout << "Invalid host_net_info: expected object or array" << std::endl;
        return nlohmann::json();
    }

//    std::cout << config["MID360"]["host_net_info"].dump(4) << std::endl;

    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open()) {
        std::cerr << "Failed to open config file for writing: " << path << std::endl;
        return nlohmann::json();
    }
    ofs << config.dump(4) << std::endl;
    ofs.close();
    if (ofs.fail()) {
        std::cerr << "Failed to write config file: " << path << std::endl;
        return nlohmann::json();
    }

    std::cout << "Updated host IP in config file: " << path << std::endl;


    return net_info;
}

void updateLidarIP(std::string path)
{
    nlohmann::json config;
    std::ifstream ifs(path);
    int detect_lidar_num = lidar_ip.size();

    if (!ifs.is_open()) {
        std::cerr << "Failed to open config file: " << path << std::endl;
        return;
    }
    try {
        ifs >> config;
    } catch (const nlohmann::json::exception& ex) {
        std::cerr << "Failed to parse config file " << path << ": " << ex.what() << std::endl;
        return;
    }
    ifs.close();

    auto it = lidar_ip.begin();

    if(!config.contains("lidar_configs") || !config["lidar_configs"].is_array() || config["lidar_configs"].empty())
    {
        std::cout << "Invalid lidar_configs in config file" << std::endl;
        return;
    }

    while(config["lidar_configs"].size() < (unsigned long)detect_lidar_num)
    {
        config["lidar_configs"].push_back(config["lidar_configs"].front());
    }

    for(int i = 0;i < detect_lidar_num; ++i,++it)
    {
    //    std::cout << config["lidar_configs"][i]["ip"] << std::endl;
        if(!config["lidar_configs"][i].contains("ip") || 
           config["lidar_configs"][i]["ip"].is_null() || 
           !config["lidar_configs"][i]["ip"].is_string())
        {
            config["lidar_configs"][i]["ip"] = *it;
            continue;
        }
        std::string ip = config["lidar_configs"][i]["ip"];
        if(lidar_ip.find(ip)!=lidar_ip.end())
        {
            continue;
        }
        config["lidar_configs"][i]["ip"] = *it;
    }

 

    config[device_config_key]["host_net_info"] = host_net_info;

//    std::cout << config.dump(4) << std::endl;

    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open()) {
        std::cerr << "Failed to open config file for writing: " << path << std::endl;
        return;
    }
    ofs << config.dump(4) << std::endl;
    ofs.close();
    if (ofs.fail()) {
        std::cerr << "Failed to write config file: " << path << std::endl;
        return;
    }

    std::cout << "Updated lidar IP in config file: " << path << std::endl;

}

void writeThread(const std::string &config_path)
{
    int seconds = 0;
    while (true &&  seconds <= 30)
    {
        sleep(1);
        if(start_write_.load())
        {
            updateLidarIP(config_path);
            return;
        }
        seconds++;
    }
    std::cout << "didn't detect lidar"<<std::endl;
}

bool waitNetWork()
{
    int seconds = 0;
    while(true && seconds <= 30)
    {
        sleep(1);
        std::string host_ip = getHostIP();
        if(!host_ip.empty())
        {
            return true;
        }
        std::cout << "wait for network server..." << std::endl;
        seconds++;
    }
    return false;
}

int main(int argc, const char *argv[]) {

    std::string root,path;

    try {
        // root = ament_index_cpp::get_package_share_directory("livox_ros_driver2");
        root = "/home/agilex/robot1_lite_nav_ws/src/livox_ros_driver2";
    } catch (const std::exception & ex) {
        std::cerr << "Failed to locate livox_ros_driver2 package: " << ex.what() << std::endl;
        return -1;
    }
    
    std::cout << "root:" << root << std::endl;

    if (!waitNetWork()) {
        std::cerr << "No usable enp5 IPv4 interface was found. Check the cable/carrier "
                  << "and configure an IPv4 address before running this program." << std::endl;
        return -1;
    }

    const char* config_env = std::getenv("LIVOX_CONFIG_FILE");
    const std::string config_file = argc > 1 ? argv[1] :
        ((config_env != nullptr && config_env[0] != '\0') ? config_env : "MID360s_config.json");
    path = config_file.front() == '/' ? config_file : root + "/config/" + config_file;
    std::cout << "path:" << path << std::endl;
    host_net_info = updateHostIP(path);
    if (host_net_info.empty()) {
        std::cerr << "Cannot initialize Livox SDK without a valid config file: " << path << std::endl;
        return -1;
    }

    if (!LivoxLidarSdkInit(path.c_str())) {
        printf("Livox Init Failed\n");
        LivoxLidarSdkUninit();
        return -1;

    }

    SetLivoxLidarInfoCallback(LidarInfoCallback,nullptr);

    std::thread t1(std::bind(&writeThread, path));
    t1.join();
    LivoxLidarSdkUninit();

//    std::string new_ip = getHostIP();
//    std::cout << "host_ip:" << new_ip << std::endl;

    return 0;
}
