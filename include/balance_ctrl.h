#pragma once

// 初始化平衡控制状态（采样初始静止倾角、复位定时器）
void balanceInit();

// Core 1 主循环调度：高频 FOC 换相 + 400Hz 定时姿态/平衡/转向闭环 + 100Hz 黑匣子记录
void balanceTick();
