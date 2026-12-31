#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <string>

#include "ip_addr.hpp"

// Slots sent to the OLED: [0] loopback, [1] wired, [2] wireless (network byte order, 0 = none).
// Interface names differ per robot (usbeth, eth0, wlan0, wlx...), so pick by type, not by name.
uint32_t ip_array[5];

static bool is_wireless(const char *ifname)
{
    return access(("/sys/class/net/" + std::string(ifname) + "/wireless").c_str(), F_OK) == 0;
}

static bool is_physical(const char *ifname)
{
    // Virtual interfaces (docker0, l4tbr0, bridges, tun, ...) have no backing device.
    return access(("/sys/class/net/" + std::string(ifname) + "/device").c_str(), F_OK) == 0;
}

void update_ip_addr(void)
{
    uint32_t lo = 0, wired = 0, wireless = 0;
    ifaddrs *ifs = nullptr;
    if (getifaddrs(&ifs) == 0)
    {
        for (ifaddrs *i = ifs; i; i = i->ifa_next)
        {
            if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET || !(i->ifa_flags & IFF_UP))
                continue;
            const uint32_t addr = reinterpret_cast<sockaddr_in *>(i->ifa_addr)->sin_addr.s_addr;
            if (i->ifa_flags & IFF_LOOPBACK)
            {
                if (!lo) lo = addr;
            }
            else if (is_wireless(i->ifa_name))
            {
                if (!wireless) wireless = addr;
            }
            else if (is_physical(i->ifa_name))
            {
                if (!wired) wired = addr;
            }
        }
        freeifaddrs(ifs);
    }
    ip_array[0] = lo;
    ip_array[1] = wired;
    ip_array[2] = wireless;
}

uint32_t get_ip_data_u32(uint8_t i)
{
    return ip_array[i];
}

uint32_t* get_ip_data_u32_all(void)
{
    return ip_array;
}
