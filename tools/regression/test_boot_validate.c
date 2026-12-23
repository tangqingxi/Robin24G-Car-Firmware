/*
 * 无 OTA bootloader 启动校验。
 * 镜像长度单位字节，应用区上限为 BOOT_APP_MAX_SIZE。
 * 合法镜像必须通过；坏 CRC、超过应用区、启动标记不符和长度过小
 * 都必须拒绝，防止跳转到不完整或未写入的应用。
 */
#include <stdio.h>
#include "boot_validate.h"

int main(void)
{
	if (!boot_validate_header(START_UP_FLAG, 24756, 1)) {
		printf("FAIL valid image rejected\n");
		return 1;
	}
	if (boot_validate_header(START_UP_FLAG, 24756, 0)) {
		printf("FAIL bad crc accepted\n");
		return 1;
	}
	if (boot_validate_header(START_UP_FLAG, BOOT_APP_MAX_SIZE + 1, 1)) {
		printf("FAIL oversized accepted\n");
		return 1;
	}
	if (boot_validate_header(0x12345678, 24756, 1)) {
		printf("FAIL bad startup flag accepted\n");
		return 1;
	}
	if (boot_validate_header(START_UP_FLAG, 0x10, 1)) {
		printf("FAIL undersized accepted\n");
		return 1;
	}
	printf("PASS boot valid/bad-crc/oversize/flag/size checks\n");
	printf("RESULT OK\n");
	return 0;
}
