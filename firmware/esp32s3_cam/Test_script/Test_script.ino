/*Arduino-esp32 version:3.3.11
 * I2C 主机测试脚本 —— 按 docs/IIC_Protocol_261019v3.md 最新协议翻新
 *
 * 从机地址：0x28（= CONFIG_I2C_SLAVE_ADDRESS）
 * 交互模型：主机先写一条 JSON 命令，再读响应（详见协议 §3）
 *   - 查询类命令（AP_Operation=3 / BASIC_INFO）返回 JSON 文本；
 *   - 其余命令读回 32 字节全 0，属正常现象（用于清空 FIFO）。
 */
#include <Arduino.h>
#include <string.h>
#include <Wire.h>

#define I2C_DEV_ADDR 0x28

/*---------------- 主机 → 从机 命令（JSON 文本） ----------------*/
#define AP_ID_command         "{\"AP_ID\":\"%s\"}"
#define AP_KEY_command        "{\"AP_KEY\":\"%s\"}"
#define AP_Operation_command  "{\"AP_Operation\":%d}"
#define ROS_PORT_command      "{\"ROS_PORT\":%d}"
#define ROS_ID_command        "{\"ROS_ID\":%d}"
#define ROS_IP_command        "{\"ROS_IP\":\"%s\"}"
#define ROS_Operation_command "{\"ROS_Operation\":1}"   /*固定，需字节完全一致*/
#define BASIC_INFO_command    "{\"BASIC_INFO\":1}"      /*固定，需字节完全一致*/
#define CAM_QUALITY_command   "{\"CAM_QUALITY\":%d}"
#define ROS_NAMESPACE_command "{\"ROS_NAMESPACE\":\"%s\"}"

/* AP_Operation 取值 */
#define Connect_operation     (0x01)
#define DisConnect_operation  (0x02)
#define InQuire_operation     (0x03)

#define RESP_BUF_SIZE  256    /*从机响应最大 256 字节（BASIC_INFO）*/

char command[100] = {0};

int scl = 16;
int sda = 17;
int freq = 100000;

/*打印从机返回的原始字节：字符串 + 十六进制*/
void log_print_buf(uint8_t *buf, size_t len){
  /*从机读回的尾部填充（空 FIFO 时总线读到 0xFF/0x00）不是响应内容，裁掉后仅显示 JSON*/
  while(len > 0 && (buf[len-1] == 0x00 || buf[len-1] == 0xFF)){
    len--;
  }
  Serial.print("  str: ");
  Serial.write(buf, len);         /*JSON 响应可直接阅读*/
  Serial.println();
  Serial.print("  hex: ");
  for(size_t i = 0; i < len; i++){
    Serial.printf("%02X ", buf[i]);
  }
  Serial.println();
}

/*写命令：JSON 文本 + STOP*/
void wire_send(const char *command_str){
  Serial.print(">> ");
  Serial.println(command_str);
  Wire.beginTransmission(I2C_DEV_ADDR);
  Wire.write((const uint8_t *)command_str, strlen(command_str));
  uint8_t error = Wire.endTransmission(true);
  Serial.printf("   endTransmission: %u\n", error);
}

/*读响应：请求 byte_num 字节，实际以从机返回为准*/
void wire_receive(int byte_num){
  delay(50);   /*写与读之间留间隔，等待从机 FreeRTOS 任务异步解析（协议 §9.1）*/
  Wire.requestFrom((uint16_t)I2C_DEV_ADDR, (size_t)byte_num, true);  /*返回 size_t 的重载，避免 uint8_t 截断*/
  size_t bytesReceived = Wire.available();  /*实际读到的字节数*/
  Serial.printf("<< requestFrom: %u bytes\n", (unsigned)bytesReceived);
  if(bytesReceived){
    uint8_t buf[RESP_BUF_SIZE] = {0};
    if(bytesReceived > sizeof(buf)){
      bytesReceived = sizeof(buf);
    }
    Wire.readBytes(buf, bytesReceived);
    log_print_buf(buf, bytesReceived);
  }
}

void setup() {
  Serial.begin(115200);
  Wire.setBufferSize(256);
  Wire.begin(sda, scl, freq);
  Serial.printf("I2C Host ready, slave=0x%02X\n", I2C_DEV_ADDR);
}

void loop() {
  static int state = 0;

  switch(state){
    case 0:   /*暂存 SSID*/
      sprintf(command, AP_ID_command, "HiwonderESP");
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 1:   /*暂存密码*/
      sprintf(command, AP_KEY_command, "hiwonder");
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 2:   /*连接（异步，写成功≠配网完成）*/
      sprintf(command, AP_Operation_command, Connect_operation);
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 3:   /*查询网络状态 → {"STATE":1|2|4|8|16}*/
      sprintf(command, AP_Operation_command, InQuire_operation);
      wire_send(command);
      wire_receive(RESP_BUF_SIZE);   /*读足 256，避免从机 FIFO 残留字节污染下一条回复*/
      state++;
      break;

    case 4:   /*暂存 ROS agent IP*/
      sprintf(command, ROS_IP_command, "192.168.1.105");
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 5:   /*暂存 ROS 端口*/
      sprintf(command, ROS_PORT_command, 1024);
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 6:   /*暂存 ROS ID（domain id）*/
      sprintf(command, ROS_ID_command, 0);
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 7:   /*提交 ROS 参数到 NVS*/
      wire_send(ROS_Operation_command);
      //wire_receive(32);
      state++;
      break;

    case 8:   /*设置话题命名空间 → 发布话题带前缀 /robot_1/...*/
      sprintf(command, ROS_NAMESPACE_command, "robot_1");
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    case 9:   /*查询基本信息 → BASIC_INFO 9 字段 JSON*/
      wire_send(BASIC_INFO_command);
      wire_receive(RESP_BUF_SIZE);
      state++;
      break;

    case 10:   /*提交摄像头图像质量*/
      sprintf(command, CAM_QUALITY_command, 80);
      wire_send(command);
      //wire_receive(32);
      state++;
      break;

    default:  /*演示结束，保持空闲*/
      static bool done = false;
      if(!done){
        Serial.println("== demo finished ==");
        done = true;
      }
      break;
  }

  delay(2000);
}
