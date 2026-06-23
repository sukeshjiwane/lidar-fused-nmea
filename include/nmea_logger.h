#ifndef NMEA_LOGGER_H
#define NMEA_LOGGER_H

#include <sys/socket.h>
#include <netinet/in.h>
#include <vector>
#include <atomic>
#include <mutex>
#include <thread>

struct nmea_msg
{
    std::string str_GPGGA;
    std::string str_GPVTG;
    std::string str_HEHDT;
    std::string str_EIROT;
    double time_received_GPGGA;
    double time_received_GPVTG;
    double time_received_HEHDT;
    double time_received_EIROT;

    // default constructor
    nmea_msg()
    {
        str_GPGGA = "empty \n";
        str_GPVTG = "empty \n";
        str_HEHDT = "empty \n";
        str_EIROT = "empty \n";
        time_received_GPGGA = 0;
        time_received_GPVTG = 0;
        time_received_HEHDT = 0;
        time_received_EIROT = 0;
    }
};

class NmeaLogger
{
public:
    NmeaLogger(int port);
    ~NmeaLogger();
    void startListeningThread();
    void stopListeningThread();
    void printNmeaMsgToConsole();

    nmea_msg readNmeaMsg();

private:
    void nmeaThread();
    void writeNmeaMsg(char *msg_string, long long int time_received);
    void closeSocket();

    int port;
    int sockfd{-1};
    struct sockaddr_in serv_addr{};
    const int MAXLINE = 1024;

    std::atomic<bool> logging_running{false};
    std::thread nmea_thread;

    // shared nmea message
    std::mutex mtx_msg;
    nmea_msg msg;
};
#endif // NMEA_LOGGER_H
