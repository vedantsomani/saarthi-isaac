/*
 * Desktop SITL: runs the unmodified flight core behind a UDP socket.
 * Every datagram is fed to the same byte-stream entry point a board would use
 * for USB/UART HIL; ACTUATOR frames are returned to the sender (lockstep).
 *
 *   fc_sitl [port] [PARAM=value ...]      default port 14660
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef int socklen_t;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#define closesocket close
#endif

#include "fc.h"

static fc_t g_fc; /* static allocation, as on the MCU */

int main(int argc, char **argv)
{
    int port = 14660;
    fc_init(&g_fc);
    for (int i = 1; i < argc; ++i) {
        char *eq = strchr(argv[i], '=');
        if (!eq) { port = atoi(argv[i]); continue; }
        *eq = '\0';
        if (!fc_param_set(&g_fc, argv[i], (float)atof(eq + 1))) {
            fprintf(stderr, "unknown parameter %s\n", argv[i]);
            return 2;
        }
    }
#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return 3;
#endif
    int sock = (int)socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in local;
    memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons((unsigned short)port);
    if (sock < 0 || bind(sock, (struct sockaddr *)&local, sizeof(local)) != 0) {
        fprintf(stderr, "cannot bind UDP 127.0.0.1:%d\n", port);
        return 4;
    }
    printf("FC_SITL_READY port=%d state_bytes=%u params=%d\n", port, (unsigned)fc_size(), fc_param_count());
    fflush(stdout);
    uint8_t in[2048], out[2048];
    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_length = sizeof(peer);
        int received = (int)recvfrom(sock, (char *)in, sizeof(in), 0, (struct sockaddr *)&peer, &peer_length);
        if (received <= 0) continue;
        if (received == 4 && memcmp(in, "QUIT", 4) == 0) break;
        size_t written = fc_handle_bytes(&g_fc, in, (size_t)received, out, sizeof(out));
        if (written) sendto(sock, (const char *)out, (int)written, 0, (struct sockaddr *)&peer, peer_length);
    }
    closesocket(sock);
#ifdef _WIN32
    WSACleanup();
#endif
    return 0;
}
