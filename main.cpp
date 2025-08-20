#include <iostream>
#include <cstdint>
#include <thread>
#include <chrono>
#include "RobStride.h"
#include <windows.h>

// int main()
// {
//     std::cout << "RobStride Motor Control Simulation - Windows Version" << std::endl;
//     std::cout << "====================================================" << std::endl;

//     uint8_t mode = 0;

//     // 无限循环模拟原始的while(1)
//     while (true)
//     {
//         std::cout << "\n[Mode " << (int)mode << "] ";

//         handleMotorMode(mode);
//         mode = 24; // 重置模式，避免无限循环同一个case
//         Sleep(50);

//         // 添加退出条件，避免真正的无限循环
//         static int loop_count = 0;
//         loop_count++;
//         if (loop_count >= 10)
//         {
//             std::cout << "\nSimulation completed after 10 iterations." << std::endl;
//             break;
//         }
//     }

//     std::cout << "\nProgram finished." << std::endl;
//     return 0;
// }