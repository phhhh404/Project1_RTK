#include <stdio.h>
#include <cstring>
#include "sockets.h"

#ifdef _WIN32
#pragma comment(lib, "WS2_32.lib")
#pragma warning(disable:4996)
#endif

bool OpenSocket(SOCKET& sock, const char IP[], const unsigned short Port)
{
#ifdef _WIN32
    WSADATA wsaData;
    SOCKADDR_IN addrSrv;

    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        return false;
    }

    sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock == INVALID_SOCKET) {
        WSACleanup();
        return false;
    }

    addrSrv.sin_addr.S_un.S_addr = inet_addr(IP);
    addrSrv.sin_family = AF_INET;
    addrSrv.sin_port = htons(Port);

    if (connect(sock, (SOCKADDR*)&addrSrv, sizeof(SOCKADDR)) == SOCKET_ERROR) {
        closesocket(sock);
        WSACleanup();
        return false;
    }
    return true;
#else
    struct sockaddr_in server_addr;

    sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
        return false;
    }

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(Port);

    if (inet_pton(AF_INET, IP, &server_addr.sin_addr) <= 0) {
        close(sock);
        return false;
    }

    if (connect(sock, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
        close(sock);
        return false;
    }
    return true;
#endif
}

void CloseSocket(SOCKET& sock)
{
#ifdef _WIN32
    closesocket(sock);
    WSACleanup();
#else
    close(sock);
#endif
}
