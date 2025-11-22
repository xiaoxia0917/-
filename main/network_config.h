#ifndef NETWORK_CONFIG_H
#define NETWORK_CONFIG_H

// ====== WiFi配置 ======
// 请修改为您的WiFi信息
#define WIFI_SSID               "xredmi"        // 您的WiFi名称
#define WIFI_PASSWORD           "66668888"    // 您的WiFi密码

// ====== WebSocket服务器配置 ======
// 示例: "ws://192.168.1.100:8080/ws"
// 示例: "wss://your-domain.com/ws" (使用SSL加密)
#define WEBSOCKET_SERVER_URI    "ws://www.tbhwyx.xyz:80"
#define WEBSOCKET_DEVICE_ID     "xiaozhi-esp32"         // 设备标识ID

// ====== 数据上传配置 ======
#define UPLOAD_INTERVAL_MS      30000    // 数据上传间隔（毫秒），默认30秒
#define HEARTBEAT_INTERVAL_MS   30000    // WebSocket心跳间隔（毫秒），默认30秒
#define RECONNECT_TIMEOUT_MS    5000     // WebSocket重连超时（毫秒），默认5秒



//名称：HiwonderESP
//密码：hiwonder


#endif
