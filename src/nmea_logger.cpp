#include <iostream>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include "nmea_logger.h"

NmeaLogger::NmeaLogger(int port)
{
    this->port = port;
}

NmeaLogger::~NmeaLogger()
{
    stopListeningThread();
}

void NmeaLogger::startListeningThread()
{
    if (logging_running.load()) return;
    logging_running = true;
    nmea_thread = std::thread(&NmeaLogger::nmeaThread, this);
}

void NmeaLogger::stopListeningThread()
{
    logging_running = false;
    if (nmea_thread.joinable())
    {
        nmea_thread.join();
    }
    closeSocket();
}

void NmeaLogger::writeNmeaMsg(char *msg_string, long long int time_received)
{
    std::lock_guard<std::mutex> lock(mtx_msg);
    std::string single_msg(msg_string);
    char separator = ',';
    size_t pos = single_msg.find(separator);
    std::string nmea_type;
    if (pos != std::string::npos)
        nmea_type = single_msg.substr(0, pos);

    if (nmea_type == "$GPGGA") { msg.str_GPGGA = single_msg; msg.time_received_GPGGA = time_received; }
    else if (nmea_type == "$GPVTG") { msg.str_GPVTG = single_msg; msg.time_received_GPVTG = time_received; }
    else if (nmea_type == "$HEHDT") { msg.str_HEHDT = single_msg; msg.time_received_HEHDT = time_received; }
    else if (nmea_type == "$EIROT") { msg.str_EIROT = single_msg; msg.time_received_EIROT = time_received; }
}

nmea_msg NmeaLogger::readNmeaMsg()
{
    std::lock_guard<std::mutex> lock(mtx_msg);
    return msg;
}

void NmeaLogger::printNmeaMsgToConsole()
{
    if (!logging_running)
        return;
    nmea_msg m = readNmeaMsg();
    std::cout << "NMEA GPGGA: " << m.time_received_GPGGA << ", " << m.str_GPGGA;
}

void NmeaLogger::closeSocket()
{
    if (sockfd >= 0) {
        close(sockfd);
        sockfd = -1;
    }
}

void NmeaLogger::nmeaThread()
{
    if ((sockfd = socket(AF_INET, SOCK_DGRAM, 0)) < 0)
        return;

    // make socket non-blocking to allow quick shutdown
    int flags = fcntl(sockfd, F_GETFL, 0);
    fcntl(sockfd, F_SETFL, flags | O_NONBLOCK);

    memset(&serv_addr, 0, sizeof(serv_addr));
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_addr.s_addr = INADDR_ANY;
    serv_addr.sin_port = htons(port);

    if (bind(sockfd, (struct sockaddr *)&serv_addr, sizeof(serv_addr)) < 0)
        return;

    char buffer[MAXLINE];
    while (logging_running) {
        memset(buffer, 0, MAXLINE);
        int n = recvfrom(sockfd, (char *)buffer, MAXLINE, 0, NULL, NULL);
        if (n > 0) {
            auto time = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            writeNmeaMsg(buffer, time);
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
}
