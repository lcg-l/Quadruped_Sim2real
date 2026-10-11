#ifndef LIVELYBOT_SERIAL_SERIAL_PORT_BINDING_H_
#define LIVELYBOT_SERIAL_SERIAL_PORT_BINDING_H_

#include <cstddef>
#include <string>
#include <vector>

namespace livelybot_serial
{
namespace hardware
{

// serial_id 显式关联硬件拓扑与持久化主机设备名称。role 仅为诊断元数据（如 FL 或 RR），YAML 中的排列顺序不作为身份依据。
struct SerialPortBinding
{
    int serial_id = 0;
    std::string role;
    std::string path;
};

// 按 serial_id 验证并索引显式备用绑定。主参考拓扑通过 robot/Serial_Type 发现设备；此工具只接受持久化身份，避免备用路径暗中依赖 /dev/ttyACM* 枚举顺序。
bool normalizeSerialPortBindings(
    const std::vector<SerialPortBinding>& configured,
    std::size_t expected_count,
    std::vector<SerialPortBinding>& indexed,
    std::string& error);

// 拒绝当前解析到同一设备的两个配置身份。独立实现便于在无硬件条件下测试歧义规则；调用者仍需先执行 realpath/stat。
bool validateResolvedSerialTargets(
    const std::vector<SerialPortBinding>& indexed,
    const std::vector<std::string>& resolved_targets,
    std::string& error);

}  // 命名空间结束：hardware
}  // 命名空间结束：livelybot_serial

#endif  // 头文件保护结束：LIVELYBOT_SERIAL_SERIAL_PORT_BINDING_H_。
