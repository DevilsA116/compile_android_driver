# GitHub Actions 用的外部驱动 Makefile（kade 会把 code/ 整个拷进内核树）
#
# 与本地版 Makefile 的区别：
#   - 固定模块名 xie.ko（本地默认随机名）
#   - 关闭 stealth（固定设备节点 /dev/xie，方便验证 ioctl）
#   - 不调用 scripts/stealth.sh，GitHub runner 上不再依赖额外脚本
obj-m += xie.o
xie-y := xie_main.o xie_task.o xie_mem.o xie_vma.o
ccflags-y += -I$(src) -DCONFIG_XIE_FAST=1 -DCONFIG_XIE_STEALTH=0
