#pragma once

// 从 ESP32 NVS Flash 加载控制参数（若版本 magic 匹配）
void storageLoadParams();

// 将当前控制参数持久化到 ESP32 NVS Flash
void storageSaveParams();
