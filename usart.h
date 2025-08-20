#ifndef HEX_PASSTHROUGH_H
#define HEX_PASSTHROUGH_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <windows.h>
#include <stdint.h>
#include <stdbool.h>
#include "RobStride.h"

/* ----------------- 配置宏 ----------------- */

/** HEX 输入缓冲区大小（包含终止符） */
#define HEX_INPUT_BUFFER_SIZE 1024

/** 解析后待发送缓冲区大小（字节） */
#define SEND_BUFFER_SIZE 512

/** 串口读取缓冲区大小（字节） */
#define READ_BUFFER_SIZE 256

    /* ----------------- 全局变量（在 .cpp 中定义） ----------------- */

    /** 串口句柄（INVALID_HANDLE_VALUE 表示未打开） */
    extern HANDLE hSerial;

    /** 退出标志（true 则退出主循环） */
    extern bool exitFlag;

    /** 模式标志：true = HEX 模式，false = ASCII 模式 */
    extern bool hexMode;

    /** HEX 输入缓冲区（以 NUL 结尾） */
    extern char hexInputBuffer[HEX_INPUT_BUFFER_SIZE];

    /** 当前 HEX 输入长度（不包括终止 NUL） */
    extern uint32_t hexInputLength;

    /* ----------------- 函数原型（并带说明） ----------------- */

    /**
     * @brief 显示命令行提示符（根据当前模式显示不同提示）
     *
     * 无参数。仅在控制台上打印提示并刷新 stdout。
     */
    void ShowPrompt(void);

    /**
     * @brief 向已打开的串口发送数据
     *
     * @param data   指向要发送字节的缓冲区
     * @param length 要发送的字节数（DWORD 类型）
     * @return true  发送函数调用成功（WriteFile 返回成功），
     *         false 写入失败或串口未打开
     *
     * 该函数不会添加任何额外尾部字节（如 CR/LF），由调用方控制。
     */
    bool SendData(const char *data, DWORD length);

    /**
     * @brief 读取串口可用数据并在控制台显示
     *
     * 无参数。内部从 hSerial 读取数据并以 HEX 或 ASCII 形式打印到控制台。
     */
    void ReadSerialData(void);

    /**
     * @brief 切换 HEX / ASCII 模式
     *
     * 无参数。切换全局 hexMode，清空 hex 输入缓冲并打印帮助简要信息。
     */
    void ToggleMode(void);

    /**
     * @brief 解析十六进制字符串并将得到的字节通过串口发送
     *
     * @param hexStr NUL 终止的十六进制字符串（允许空格作为分隔）
     * @return true  解析并发送成功（至少调用了 SendData 并返回 true）
     *         false 解析错误或发送失败
     *
     * 要求输入包含偶数个有效十六进制字符（空格会被忽略）。
     */
    bool ParseAndSendHex(const char *hexStr);

    /**
     * @brief 处理来自键盘的单个字符（HEX 模式下）
     *
     * @param ch 按下的字符（通常来自 _getch()）
     * @return true  本函数处理了该字符（无需主循环再次处理）
     *         false 未处理（可由调用者做默认处理）
     *
     * 在回车时会触发 ParseAndSendHex 并清空缓存；退格会删除最后一字符。
     */
    bool ProcessHexInput(char ch);

    /**
     * @brief 在控制台打印帮助信息（操作说明）
     *
     * 无参数。打印所有可用快捷键和模式说明。
     */
    void ShowHelp(void);

    /**
     * @brief 打开并配置串口
     *
     * @param portName 串口名称，例如 "COM3"
     * @param baudRate 波特率，例如 9600、115200
     * @return true  打开并配置成功
     *         false 打开或配置失败（同时会关闭句柄并将 hSerial 设为 INVALID_HANDLE_VALUE）
     *
     * 此函数会设置 DCB、超时、DTR/RTS 等常用选项，并清空收发缓存。
     */
    bool OpenSerialPort(const char *portName, DWORD baudRate);

    /**
     * @brief 扫描系统中可用的 COM 端口并在控制台列出
     *
     * 无参数。只是枚举 COM1..COM20（可按需调整）并打印可用端口。
     */
    void ScanPorts(void);

    /**
     * @brief 主透传循环函数（键盘和串口交互）
     *
     * 无参数。读取串口、处理键盘按键（切换模式、发送数据、退出等），
     * 直到 exitFlag 或者用户退出为止。
     */
    void PassthroughLoop(void);

    /**
     * @brief 控制台 Ctrl 事件处理函数（用于捕获 Ctrl+C / 关闭窗口）
     *
     * @param fdwCtrlType 事件类型（由 Windows 传入）
     * @return TRUE  如果处理了该事件（程序将不交由系统默认处理）
     *         FALSE 否则
     *
     * 请通过 SetConsoleCtrlHandler(CtrlHandler, TRUE) 注册此函数。
     */
    BOOL WINAPI CtrlHandler(DWORD fdwCtrlType);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* HEX_PASSTHROUGH_H */
