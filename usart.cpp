#include <windows.h>
#include <cstdio>
#include <conio.h>
#include <cstring>
#include <cstdlib>
#include <cctype>
#include "RobStride.h"

// 全局变量
HANDLE hSerial = INVALID_HANDLE_VALUE;
bool exitFlag = false;
bool hexMode = false;
char hexInputBuffer[1024] = {0}; // HEX输入缓冲区，可容纳多个字节
UINT32 hexInputLength = 0;

// 显示输入提示符
void ShowPrompt()
{
    if (hexMode)
    {
        printf("HEX> %s", hexInputBuffer);
    }
    else
    {
        printf("ASCII> ");
    }
    fflush(stdout);
}

// 发送数据
bool SendData(const char *data, DWORD length)
{
    if (hSerial == INVALID_HANDLE_VALUE)
        return false;

    DWORD bytesWritten;
    bool result = WriteFile(hSerial, data, length, &bytesWritten, NULL);

    if (result && bytesWritten > 0)
    {
        printf("\n[TX %s] ", hexMode ? "HEX" : "ASCII");
        if (hexMode)
        {
            for (DWORD i = 0; i < bytesWritten; i++)
            {
                printf("%02X ", (unsigned char)data[i]);
            }
        }
        else
        {
            for (DWORD i = 0; i < bytesWritten; i++)
            {
                char c = data[i];
                if (c == '\r')
                    printf("<CR>");
                else if (c == '\n')
                    printf("<LF>");
                else if (c >= 32 && c <= 126)
                    printf("%c", c);
                else
                    printf("<%02X>", (unsigned char)c);
            }
        }
        printf("\n");
    }

    return result;
}

// 读取数据并显示
void ReadSerialData()
{
    if (hSerial == INVALID_HANDLE_VALUE)
        return;

    uint8_t buffer[256];
    DWORD bytesRead;

    if (ReadFile(hSerial, buffer, sizeof(buffer) - 1, &bytesRead, NULL) && bytesRead > 0)
    {
        Parse_Custom_CANFrame(buffer, bytesRead);
        printf("\n[RX %s] ", hexMode ? "HEX" : "ASCII");

        if (hexMode)
        {
            for (DWORD i = 0; i < bytesRead; i++)
            {
                printf("%02X ", (unsigned char)buffer[i]);
                if ((i + 1) % 16 == 0)
                    printf("\n         ");
            }
        }
        else
        {
            for (DWORD i = 0; i < bytesRead; i++)
            {
                char c = buffer[i];
                if (c == '\r')
                {
                    printf("<CR>");
                }
                else if (c == '\n')
                {
                    printf("<LF>");
                }
                else if (c >= 32 && c <= 126)
                {
                    printf("%c", c);
                }
                else
                {
                    printf("<%02X>", (unsigned char)c);
                }
            }
        }
        printf("\n");
        ShowPrompt();
        fflush(stdout);
    }
}

// 切换模式
void ToggleMode()
{
    hexMode = !hexMode;
    hexInputLength = 0;
    memset(hexInputBuffer, 0, sizeof(hexInputBuffer));

    printf("\n=== Switched to %s mode ===\n", hexMode ? "HEX" : "ASCII");
    if (hexMode)
    {
        printf("HEX mode: Enter hex string, press Enter to send all at once\n");
        printf("Examples:\n");
        printf("  414243        -> sends ABC\n");
        printf("  41 42 43      -> sends ABC (spaces ignored)\n");
        printf("  414243 0D0A   -> sends ABC<CR><LF>\n");
        printf("Use backspace to edit, Enter to send, F1 to switch mode\n");
    }
    else
    {
        printf("ASCII mode: Type directly, Enter sends CR+LF\n");
    }
    ShowPrompt();
}

// 解析HEX字符串并发送
bool ParseAndSendHex(const char *hexStr)
{
    char sendBuffer[512];
    UINT32 sendLength = 0;
    char tempHex[3] = {0};
    int hexIndex = 0;

    printf("\n[Parsing] %s\n", hexStr);

    for (int i = 0; hexStr[i] != '\0' && sendLength < sizeof(sendBuffer); i++)
    {
        char c = hexStr[i];

        // 跳过空格和其他非十六进制字符
        if (c == ' ' || c == '\t' || c == '\n' || c == '\r')
        {
            continue;
        }

        // 检查是否为有效的十六进制字符
        if (!isxdigit(c))
        {
            printf("Invalid hex character: %c at position %d\n", c, i);
            return false;
        }

        // 收集两个十六进制字符组成一个字节
        tempHex[hexIndex++] = toupper(c);

        if (hexIndex == 2)
        {
            // 转换为字节
            unsigned int value;
            if (sscanf(tempHex, "%x", &value) == 1)
            {
                sendBuffer[sendLength++] = (char)value;
                printf("Parsed: %s -> 0x%02X (%d)\n", tempHex, value, value);
            }
            else
            {
                printf("Failed to parse hex: %s\n", tempHex);
                return false;
            }
            hexIndex = 0;
            memset(tempHex, 0, sizeof(tempHex));
        }
    }

    // 如果有单独的十六进制字符，报错
    if (hexIndex != 0)
    {
        printf("Incomplete hex byte: %s (need even number of hex digits)\n", tempHex);
        return false;
    }

    if (sendLength > 0)
    {
        printf("[Sending %d bytes] ", sendLength);
        for (unsigned int i = 0; i < sendLength; i++)
        {
            printf("%02X ", (unsigned char)sendBuffer[i]);
        }
        printf("\n");

        return SendData(sendBuffer, sendLength);
    }

    printf("No data to send\n");
    return false;
}

// 处理HEX输入
bool ProcessHexInput(char ch)
{
    if (ch == '\r' || ch == '\n')
    {
        // 回车键 - 解析并发送整个HEX字符串
        if (hexInputLength > 0)
        {
            hexInputBuffer[hexInputLength] = '\0';
            ParseAndSendHex(hexInputBuffer);
        }

        // 清空输入缓冲区
        hexInputLength = 0;
        memset(hexInputBuffer, 0, sizeof(hexInputBuffer));
        printf("\n");
        ShowPrompt();
        return true;
    }
    else if (ch == '\b')
    {
        // 退格键 - 删除最后一个字符
        if (hexInputLength > 0)
        {
            hexInputLength--;
            hexInputBuffer[hexInputLength] = '\0';
            printf("\b \b");
            fflush(stdout);
        }
        return true;
    }
    else if (isxdigit(ch) || ch == ' ')
    {
        // 十六进制字符或空格 - 添加到缓冲区
        if (hexInputLength < sizeof(hexInputBuffer) - 1)
        {
            ch = toupper(ch);
            hexInputBuffer[hexInputLength++] = ch;
            printf("%c", ch);
            fflush(stdout);
        }
        return true;
    }
    else if (ch >= 32 && ch <= 126)
    {
        // 其他可打印字符 - 忽略但提示
        printf("\n[Ignored non-hex char: '%c']\n", ch);
        ShowPrompt();
        return true;
    }

    return false;
}

// 显示帮助信息
void ShowHelp()
{
    printf("\n=== Help ===\n");
    printf("F1         - Toggle ASCII/HEX mode\n");
    printf("ESC        - Exit program\n");
    printf("F2         - Show this help\n");
    printf("\nASCII Mode:\n");
    printf("  Enter      - Send CR+LF (\\r\\n)\n");
    printf("  Backspace  - Send backspace\n");
    printf("  Other keys - Send directly\n");
    printf("\nHEX Mode (Batch Send):\n");
    printf("  0-9, A-F   - Enter hex digits\n");
    printf("  Space      - Separator (optional)\n");
    printf("  Enter      - Parse and send ALL hex data at once\n");
    printf("  Backspace  - Delete last character\n");
    printf("  Examples:\n");
    printf("    414243           -> sends ABC (3 bytes)\n");
    printf("    41 42 43         -> sends ABC (spaces ignored)\n");
    printf("    48656C6C6F       -> sends Hello (5 bytes)\n");
    printf("    414243 0D0A      -> sends ABC<CR><LF> (5 bytes)\n");
    printf("    1B5B324A         -> sends ESC[2J (4 bytes)\n");
    printf("    FF FE 00 01      -> sends 4 bytes\n");
    printf("\nNote: HEX mode requires even number of hex digits!\n");
    printf("============\n");
    ShowPrompt();
}

// 打开串口
bool OpenSerialPort(const char *portName, DWORD baudRate)
{
    hSerial = CreateFileA(portName,
                          GENERIC_READ | GENERIC_WRITE,
                          0, NULL,
                          OPEN_EXISTING,
                          FILE_ATTRIBUTE_NORMAL,
                          NULL);

    if (hSerial == INVALID_HANDLE_VALUE)
    {
        printf("Error: Cannot open %s (Error code: %lu)\n", portName, GetLastError());
        return false;
    }

    DCB dcbSerialParams = {0};
    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);

    if (!GetCommState(hSerial, &dcbSerialParams))
    {
        printf("Error: Cannot get comm state\n");
        CloseHandle(hSerial);
        hSerial = INVALID_HANDLE_VALUE;
        return false;
    }

    dcbSerialParams.BaudRate = baudRate;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity = NOPARITY;
    dcbSerialParams.fBinary = TRUE;
    dcbSerialParams.fDtrControl = DTR_CONTROL_ENABLE;
    dcbSerialParams.fRtsControl = RTS_CONTROL_ENABLE;

    if (!SetCommState(hSerial, &dcbSerialParams))
    {
        printf("Error: Cannot set comm state\n");
        CloseHandle(hSerial);
        hSerial = INVALID_HANDLE_VALUE;
        return false;
    }

    COMMTIMEOUTS timeouts = {0};
    timeouts.ReadIntervalTimeout = 1;
    timeouts.ReadTotalTimeoutConstant = 1;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = 1000;
    timeouts.WriteTotalTimeoutMultiplier = 0;

    if (!SetCommTimeouts(hSerial, &timeouts))
    {
        printf("Error: Cannot set timeouts\n");
        CloseHandle(hSerial);
        hSerial = INVALID_HANDLE_VALUE;
        return false;
    }

    PurgeComm(hSerial, PURGE_RXCLEAR | PURGE_TXCLEAR);

    printf("Port %s opened at %lu baud\n", portName, baudRate);
    printf("Mode: %s | Press F1 to toggle mode, ESC to exit\n", hexMode ? "HEX" : "ASCII");
    printf("========================================\n");

    return true;
}

// 扫描可用串口
void ScanPorts()
{
    printf("Scanning available ports...\n");
    bool found = false;

    for (int i = 1; i <= 20; i++)
    {
        char portName[10];
        sprintf(portName, "COM%d", i);

        HANDLE hPort = CreateFileA(portName, GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
        if (hPort != INVALID_HANDLE_VALUE)
        {
            printf("  %s - Available\n", portName);
            CloseHandle(hPort);
            found = true;
        }
    }

    if (!found)
    {
        printf("  No available ports found\n");
    }
    printf("\n");
}

// 主透传循环
void PassthroughLoop()
{
    printf("Entering passthrough mode...\n");
    ShowPrompt();
    static char inputBuffer[256] = {0}; // 输入缓冲区
    static int bufferPos = 0;           // 缓冲区位置
    while (!exitFlag)
    {
        ReadSerialData();

        if (_kbhit())
        {
            char ch = _getch();
            while (_kbhit())
                ;

            // 处理功能键
            if (ch == 0 || ch == -32)
            {
                ch = _getch();

                switch (ch)
                {
                case 59: // F1
                    ToggleMode();
                    continue;
                case 60: // F2
                    ShowHelp();
                    continue;
                }
            }

            if (ch == 27)
            {
                printf("\nExiting...\n");
                break;
            }

            if (hexMode)
            {
                ProcessHexInput(ch);
            }
            else
            {
                if (ch == '\r') // 回车键
                {
                    // 如果缓冲区有内容，处理完整的输入
                    if (bufferPos > 0)
                    {
                        inputBuffer[bufferPos] = '\0';

                        // 检查是否为纯数字
                        int isNumber = 1;
                        for (int i = 0; i < bufferPos; i++)
                        {
                            if (!isdigit(inputBuffer[i]))
                            {
                                isNumber = 0;
                                break;
                            }
                        }

                        if (isNumber)
                        {
                            // 处理数字命令
                            int motorValue = atoi(inputBuffer);
                            handleMotorMode(motorValue);
                        }
                        else
                        {
                            // 发送非数字字符串
                            SendData(inputBuffer, bufferPos);
                        }

                        // 清空缓冲区
                        bufferPos = 0;
                        memset(inputBuffer, 0, sizeof(inputBuffer));
                    }

                    SendData("\r\n", 2);
                    ShowPrompt();
                }
                else if (ch == '\b') // 退格键
                {
                    if (bufferPos > 0)
                    {
                        bufferPos--;
                        inputBuffer[bufferPos] = '\0';
                        printf("\b \b"); // 在屏幕上删除字符
                    }
                    SendData("\b", 1);
                }
                else if (ch >= 32 && ch <= 126) // 可打印字符
                {
                    // 添加到缓冲区
                    if (bufferPos < sizeof(inputBuffer) - 1)
                    {
                        inputBuffer[bufferPos] = ch;
                        bufferPos++;
                        printf("%c", ch); // 回显字符
                    }
                }
                else
                {
                    // 其他控制字符直接发送
                    SendData(&ch, 1);
                }
            }
        }

        Sleep(1);
    }
}

// Ctrl+C处理
BOOL WINAPI CtrlHandler(DWORD fdwCtrlType)
{
    switch (fdwCtrlType)
    {
    case CTRL_C_EVENT:
    case CTRL_CLOSE_EVENT:
        printf("\nReceived exit signal\n");
        exitFlag = true;
        return TRUE;
    default:
        return FALSE;
    }
}
bool InitSerialFromArgs(int argc, char *argv[])
{
    SetConsoleTitle("Serial Passthrough - ASCII/HEX Mode");
    SetConsoleCtrlHandler(CtrlHandler, TRUE);
    char portName[20] = "COM4";
    DWORD baudRate = 921600;

    printf("=== Serial Passthrough with HEX Support ===\n\n");

    strcpy(portName, "COM4");
    baudRate = 921600;
    hexMode = false;

    // 从命令行参数读取
    if (argc >= 2)
        strcpy(portName, argv[1]);
    if (argc >= 3)
    {
        baudRate = atol(argv[2]);
        if (baudRate == 0)
            baudRate = 921600; // 默认波特率
    }
    if (argc >= 4 && (strcmp(argv[3], "hex") == 0 || strcmp(argv[3], "HEX") == 0))
        hexMode = true;

    // 如果没有提供端口，交互式输入
    if (argc < 2)
    {
        ScanPorts();

        printf("Enter port name (default COM4): ");
        char input[50];
        fgets(input, sizeof(input), stdin);
        char *newline = strchr(input, '\n');
        if (newline)
            *newline = '\0';
        if (strlen(input) > 0)
            strcpy(portName, input);

        printf("Enter baud rate (default 921600): ");
        fgets(input, sizeof(input), stdin);
        long rate = atol(input);
        if (rate > 0)
            baudRate = rate;

        printf("Start in HEX mode? (y/N): ");
        fgets(input, sizeof(input), stdin);
        if (input[0] == 'y' || input[0] == 'Y')
            hexMode = true;
    }

    printf("\nOpening %s at %lu baud in %s mode...\n",
           portName, baudRate, hexMode ? "HEX" : "ASCII");

    return OpenSerialPort(portName, baudRate);
}

int main(int argc, char *argv[])
{
    while (!InitSerialFromArgs(argc, argv))
    {
        printf("Serial port initialization failed. Please chec the port number or baud rate parameters and run the program again.\n");
    }

    PassthroughLoop();

    if (hSerial != INVALID_HANDLE_VALUE)
    {
        CloseHandle(hSerial);
        printf("Port closed\n");
    }

    printf("\nPress any key to exit...\n");
    _getch();

    return 0;
}

/*
编译命令:
g++ -o hex_passthrough.exe hex_passthrough.cpp -static -static-libgcc -static-libstdc++

如果静态链接失败，使用:
g++ -o hex_passthrough.exe hex_passthrough.cpp

使用方法:
hex_passthrough.exe                       # 交互模式
hex_passthrough.exe COM3                  # 指定端口
hex_passthrough.exe COM3 115200           # 指定端口和波特率
hex_passthrough.exe COM3 115200 hex       # 以HEX模式启动
*/