#define USE_ETHERNET_GENERIC true
#define USE_W5500 true
#define BOARD_SPI_CLOCK 20000000

#include <Ethernet_Generic.h>
#include <esp32_w5500.h>

// W5500を固定IP 192.168.10.esp32_id で初期化し、UDPポート8888で待ち受けを始める
void init_w5500(int esp32_id, EthernetUDP *udp)
{
    const int W5500_CS_PIN = 5;

    byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, esp32_id};
    IPAddress ip(192, 168, 10, esp32_id);
    IPAddress subnet(255, 255, 255, 0);

    Ethernet.init(W5500_CS_PIN);
    Ethernet.begin(mac, ip, ip, ip, subnet);

    if (Ethernet.hardwareStatus() == EthernetNoHardware) {
        Serial.println("W5500 not found! Check wiring.");
        while (true)
            delay(1);
    }

    udp->begin(8888);
}

// UDPパケットを1つ受け取り、12バイトならpacketに書き込んでtrueを返す
bool receive_packet(EthernetUDP *udp, RxPacket *packet)
{
    int packet_size = udp->parsePacket();

    if (!packet_size) {
        return false;
    }

    if (packet_size != sizeof(RxPacket)) {
        char flush_buf[256];
        udp->read(flush_buf, 256);
        return false;
    }

    udp->read((uint8_t *)packet, sizeof(RxPacket));
    return true;
}

// TxPacketをPCのUDPポート12345へ送る
void send_packet(TxPacket *packet, EthernetUDP *udp, const char *pc_ip)
{
    int pc_port = 12345;
    udp->beginPacket(pc_ip, pc_port);
    udp->write((const uint8_t *)packet, sizeof(TxPacket));
    udp->endPacket();
}
