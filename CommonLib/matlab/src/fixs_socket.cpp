// fixs_socket: host-PC TCP transport of the FIXS Simulink block (Windows).
//
// Parameters: TrafficLayer IP (char), port, enable log (0/1), receive bytes, send bytes.
// Inputs:  t, traffic step dt, enable connection (boolean), send bytes (uint8), send length.
// Outputs: received bytes (uint8), received length, connection state (3 = connected),
//          vehicles dropped so far.
//
// Once per traffic step it sends the block's message and blocks until TrafficLayer's
// reply has arrived. Only whole vehicle records that fit the receive width are kept;
// the rest of the message is read and discarded so the stream stays aligned. The
// received length is non-zero only in the step right after a message arrives.

#define S_FUNCTION_NAME fixs_socket
#define S_FUNCTION_LEVEL 2

#include "simstruc.h"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#pragma comment(lib, "Ws2_32.lib")

enum { P_IP, P_PORT, P_LOG, P_RXSIZE, P_TXSIZE, NPARAMS };

#define HEADER_SIZE 9
#define RECORD_HEADER_SIZE 3
#define VEHICLE_RECORD 1

struct Conn {
    SOCKET sock = INVALID_SOCKET;
    bool wsa = false;
    bool connected = false;
    bool fresh = false;
    double tStart = 0.0;
    double tLastStep = 0.0;
    int rxN = 0;
    double dropped = 0.0;
    bool warned = false;
    std::string ip;
    int port = 0;
    int log = 0;
};

static int paramInt(SimStruct* S, int idx) {
    return (int)std::lround(mxGetScalar(ssGetSFcnParam(S, idx)));
}

#define MDL_CHECK_PARAMETERS
#if defined(MDL_CHECK_PARAMETERS) && defined(MATLAB_MEX_FILE)
static void mdlCheckParameters(SimStruct* S)
{
    if (!mxIsChar(ssGetSFcnParam(S, P_IP))) {
        ssSetErrorStatus(S, "fixs_socket: parameter 1 must be the TrafficLayer IP address (char)");
        return;
    }
    for (int k = P_PORT; k < NPARAMS; ++k) {
        const mxArray* p = ssGetSFcnParam(S, k);
        if (!mxIsNumeric(p) || mxGetNumberOfElements(p) != 1) {
            ssSetErrorStatus(S, "fixs_socket: parameters 2-5 must be numeric scalars (port, log, rx bytes, tx bytes)");
            return;
        }
    }
    if (paramInt(S, P_RXSIZE) < HEADER_SIZE || paramInt(S, P_TXSIZE) < HEADER_SIZE + RECORD_HEADER_SIZE) {
        ssSetErrorStatus(S, "fixs_socket: receive/send widths are too small for a FIXS message");
    }
}
#endif

static void mdlInitializeSizes(SimStruct* S)
{
    ssSetNumSFcnParams(S, NPARAMS);
#if defined(MATLAB_MEX_FILE)
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) return;
    mdlCheckParameters(S);
    if (ssGetErrorStatus(S) != NULL) return;
#endif
    for (int k = 0; k < NPARAMS; ++k) ssSetSFcnParamTunable(S, k, false);

    const int rxSize = paramInt(S, P_RXSIZE);
    const int txSize = paramInt(S, P_TXSIZE);

    if (!ssSetNumInputPorts(S, 5)) return;
    for (int k = 0; k < 5; ++k) {
        ssSetInputPortWidth(S, k, 1);
        ssSetInputPortRequiredContiguous(S, k, true);
        ssSetInputPortDirectFeedThrough(S, k, 0);   // all inputs are used in mdlUpdate only
    }
    ssSetInputPortDataType(S, 2, SS_BOOLEAN);
    ssSetInputPortWidth(S, 3, txSize);
    ssSetInputPortDataType(S, 3, SS_UINT8);

    if (!ssSetNumOutputPorts(S, 4)) return;
    ssSetOutputPortWidth(S, 0, rxSize);
    ssSetOutputPortDataType(S, 0, SS_UINT8);
    for (int k = 1; k < 4; ++k) ssSetOutputPortWidth(S, k, 1);

    ssSetNumDWork(S, 1);
    ssSetDWorkWidth(S, 0, rxSize);
    ssSetDWorkDataType(S, 0, SS_UINT8);
    ssSetNumPWork(S, 1);
    ssSetNumSampleTimes(S, 1);
    ssSetOperatingPointCompliance(S, USE_DEFAULT_OPERATING_POINT);
    ssSetOptions(S, 0);
}

static void mdlInitializeSampleTimes(SimStruct* S)
{
    ssSetSampleTime(S, 0, INHERITED_SAMPLE_TIME);
    ssSetOffsetTime(S, 0, 0.0);
}

static Conn* conn(SimStruct* S) { return (Conn*)ssGetPWork(S)[0]; }

static void closeConn(Conn* c)
{
    if (c->sock != INVALID_SOCKET) {
        shutdown(c->sock, SD_BOTH);
        closesocket(c->sock);
        c->sock = INVALID_SOCKET;
    }
    c->connected = false;
}

#define MDL_START
static void mdlStart(SimStruct* S)
{
    Conn* c = new Conn();
    ssGetPWork(S)[0] = c;

    char ip[64] = {0};
    mxGetString(ssGetSFcnParam(S, P_IP), ip, sizeof(ip));
    c->ip = ip;
    c->port = paramInt(S, P_PORT);
    c->log = paramInt(S, P_LOG);
    memset(ssGetDWork(S, 0), 0, ssGetDWorkWidth(S, 0));

    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        ssSetErrorStatus(S, "fixs_socket: WSAStartup failed");
        return;
    }
    c->wsa = true;
    c->sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (c->sock == INVALID_SOCKET) {
        ssSetErrorStatus(S, "fixs_socket: could not create a socket");
        return;
    }
    // TrafficLayer streams each message in chunks; without this Nagle stalls the 10 Hz lockstep.
    int one = 1;
    setsockopt(c->sock, IPPROTO_TCP, TCP_NODELAY, (char*)&one, sizeof(one));
}

static void mdlOutputs(SimStruct* S, int_T tid)
{
    Conn* c = conn(S);
    uint8_T* rx = (uint8_T*)ssGetOutputPortSignal(S, 0);
    real_T* rxN = ssGetOutputPortRealSignal(S, 1);
    real_T* state = ssGetOutputPortRealSignal(S, 2);
    real_T* dropped = ssGetOutputPortRealSignal(S, 3);
    if (c->fresh) {
        memcpy(rx, ssGetDWork(S, 0), c->rxN);
        *rxN = c->rxN;
    } else {
        *rxN = 0;
    }
    *state = c->connected ? 3.0 : 0.0;
    *dropped = c->dropped;
}

// Read exactly n bytes. Returns false on error or a closed connection.
static bool recvExact(SOCKET s, char* buf, int n)
{
    int got = 0;
    while (got < n) {
        int r = recv(s, buf + got, n - got, 0);
        if (r <= 0) return false;
        got += r;
    }
    return true;
}

static bool discard(SOCKET s, int n)
{
    char sink[512];
    while (n > 0) {
        int want = n < (int)sizeof(sink) ? n : (int)sizeof(sink);
        if (!recvExact(s, sink, want)) return false;
        n -= want;
    }
    return true;
}

static bool sendAll(SOCKET s, const char* buf, int n)
{
    int sent = 0;
    while (sent < n) {
        int r = send(s, buf + sent, n - sent, 0);
        if (r <= 0) return false;
        sent += r;
    }
    return true;
}

// One whole TrafficLayer message into hold (when keep), whole vehicle records only.
// The header's total size is rewritten to what was kept. Returns false on a broken stream.
static bool recvMessage(Conn* c, uint8_T* hold, int cap, bool keep, int* stored, int* droppedNow)
{
    char hdr[HEADER_SIZE];
    if (!recvExact(c->sock, hdr, HEADER_SIZE)) return false;
    uint32_T total = 0;
    memcpy(&total, hdr + 5, sizeof(total));
    if (total < HEADER_SIZE) return false;
    if (keep) memcpy(hold, hdr, HEADER_SIZE);
    int n = HEADER_SIZE;
    int remaining = (int)total - HEADER_SIZE;
    *droppedNow = 0;
    while (remaining > 0) {
        char rh[RECORD_HEADER_SIZE];
        if (remaining < RECORD_HEADER_SIZE || !recvExact(c->sock, rh, RECORD_HEADER_SIZE)) return false;
        uint16_T size = 0;
        memcpy(&size, rh, sizeof(size));
        if (size < RECORD_HEADER_SIZE || size > remaining) return false;
        const bool vehicle = (uint8_T)rh[2] == VEHICLE_RECORD;
        const int body = size - RECORD_HEADER_SIZE;
        if (keep && vehicle && n + size <= cap) {
            memcpy(hold + n, rh, RECORD_HEADER_SIZE);
            if (body > 0 && !recvExact(c->sock, (char*)hold + n + RECORD_HEADER_SIZE, body)) return false;
            n += size;
        } else {
            if (keep && vehicle) ++*droppedNow;
            if (!discard(c->sock, body)) return false;
        }
        remaining -= size;
    }
    if (keep) {
        uint32_T kept = (uint32_T)n;
        memcpy(hold + 5, &kept, sizeof(kept));
    }
    *stored = n;
    return true;
}

#define MDL_UPDATE
static void mdlUpdate(SimStruct* S, int_T tid)
{
    Conn* c = conn(S);
    c->fresh = false;
    if (c->sock == INVALID_SOCKET) return;

    const real_T t = *(const real_T*)ssGetInputPortSignal(S, 0);
    const real_T dt = *(const real_T*)ssGetInputPortSignal(S, 1);
    const bool enable = *(const boolean_T*)ssGetInputPortSignal(S, 2);
    const uint8_T* tx = (const uint8_T*)ssGetInputPortSignal(S, 3);
    const int txN = (int)*(const real_T*)ssGetInputPortSignal(S, 4);

    if (!c->connected) {
        if (!enable) return;
        sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons((u_short)c->port);
        inet_pton(AF_INET, c->ip.c_str(), &addr.sin_addr);
        if (connect(c->sock, (sockaddr*)&addr, sizeof(addr)) != 0) {
            static char msg[200];
            snprintf(msg, sizeof(msg), "fixs_socket: cannot connect to TrafficLayer at %s:%d (error %d). Start TrafficLayer first.",
                     c->ip.c_str(), c->port, WSAGetLastError());
            ssSetErrorStatus(S, msg);
            return;
        }
        c->connected = true;
        c->tStart = t;
        printf("FIXS: connected to TrafficLayer at %s:%d\n", c->ip.c_str(), c->port);
        // TrafficLayer speaks first; that message only starts the lockstep.
        int n = 0, d = 0;
        if (!recvMessage(c, NULL, 0, false, &n, &d)) {
            closeConn(c);
            ssSetStopRequested(S, 1);
            return;
        }
        c->tLastStep = t - dt;   // so this step sends
    }

    if (t - c->tLastStep + 1e-5 < dt) return;
    c->tLastStep = t;

    if (txN > 0 && !sendAll(c->sock, (const char*)tx, txN)) {
        printf("FIXS: TrafficLayer closed the connection while sending; stopping.\n");
        closeConn(c);
        ssSetStopRequested(S, 1);
        return;
    }
    int n = 0, droppedNow = 0;
    const int cap = (int)ssGetDWorkWidth(S, 0);
    if (!recvMessage(c, (uint8_T*)ssGetDWork(S, 0), cap, true, &n, &droppedNow)) {
        printf("FIXS: TrafficLayer closed the connection; stopping.\n");
        closeConn(c);
        ssSetStopRequested(S, 1);
        return;
    }
    c->rxN = n;
    c->fresh = true;
    c->dropped += droppedNow;
    if (droppedNow > 0 && !c->warned) {
        c->warned = true;
        printf("FIXS: %d vehicle record(s) did not fit the block's receive width (%d B) at t=%.2f; "
               "raise Max vehicles. Further drops are counted in status.nDropped only.\n", droppedNow, cap, t);
    }
    if (c->log) {
        printf("FIXS t=%.3f: sent %d B, received %d B, dropped %d\n", t, txN, n, droppedNow);
    }
}

static void mdlTerminate(SimStruct* S)
{
    Conn* c = conn(S);
    if (c == NULL) return;
    closeConn(c);
    if (c->wsa) WSACleanup();
    delete c;
    ssGetPWork(S)[0] = NULL;
}

#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif
