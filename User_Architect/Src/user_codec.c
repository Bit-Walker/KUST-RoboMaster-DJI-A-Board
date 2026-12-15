/* 包含头文件 ----------------------------------------------------------------*/
#include "../user_codec.h"
#include <string.h>

/* 私有宏定义 ----------------------------------------------------------------*/
#define MIN(a,b) (((a) < (b)) ? (a) : (b))

/* 私有函数 ------------------------------------------------------------------*/

/**
* @brief 获取指定位宽的掩码
* @param bitwidth 位宽
* @return 掩码
*/
static uint32_t get_mask(const uint8_t bitwidth) {
    if (32 - bitwidth <= 0 )
        return 0xFFFFFFFF;
    if (32 - bitwidth == 32)
        return 0x00000000;
    return 0xFFFFFFFFU >> (32 - bitwidth);
}

/* 函数体 --------------------------------------------------------------------*/

/**
* @brief 初始化编解码器
* @param codec      编解码器结构体指针
* @param ptr        数据缓冲区指针
* @param byte_order 字节序
*/
void Codec_Init(CODEC *codec, uint8_t *ptr, const Byte_Order byte_order) {
    memset(codec, 0, sizeof(CODEC));

    codec->ptr = ptr;
    codec->byte_order = byte_order;
    codec->byte_index = 0;
    codec->bit_index = 7;
}

/**
* @brief 跳过缓冲区中的位
* @param codec      编解码器结构体指针
* @param bitwidth   跳过的位宽
*/
void Codec_Decode_Skip(CODEC *codec, const uint8_t bitwidth) {
    uint8_t bits_remaining = bitwidth;
    while (bits_remaining > 0) {
        bits_remaining--;
        if (codec->bit_index == 0) {
            codec->bit_index = 7;
            codec->byte_index++;
        }else {
            codec->bit_index--;
        }
    }
}

/**
* @brief 从缓冲区解码无符号数据
* @param codec    编解码器结构体指针
* @param bitwidth 解码位宽
* @return 解码得到的无符号值
*/
uint32_t Codec_Decode_Unsigned(CODEC *codec, const uint8_t bitwidth) {
    uint32_t result = 0;
    uint8_t bits_remaining = bitwidth;
    while (bits_remaining > 0) {
        const uint8_t bits_available_in_byte = codec->bit_index + 1;
        const uint8_t bits_to_read = MIN(bits_remaining, bits_available_in_byte);

        const uint8_t mask = get_mask(bits_to_read);
        const uint32_t bits_decoded = (uint32_t) (codec->ptr[codec->byte_index] >> (bits_available_in_byte - bits_to_read)) & mask;


        if (codec->byte_order == Big_Endian) {
            result = (result << bits_to_read) | bits_decoded;
        } else {
            result = (bits_decoded << (bitwidth - bits_remaining)) | result;
        }

        bits_remaining  -= bits_to_read;

        if (codec->bit_index + 1 == bits_to_read) {
            codec->bit_index = 7;
            codec->byte_index++;
        }else {
            codec->bit_index -= bits_to_read;
        }
    }
    return result;
}

/**
* @brief 从缓冲区解码有符号数据
* @param codec    编解码器结构体指针
* @param bitwidth 解码位宽
* @return 解码得到的有符号值
*/
int32_t Codec_Decode_Signed(CODEC *codec, const uint8_t bitwidth) {
    if (bitwidth == 0 || bitwidth > 32)
        return 0;

    const uint32_t unsigned_value = Codec_Decode_Unsigned(codec, bitwidth);

    const uint32_t sign_bit = 1U << (bitwidth - 1);
    if (unsigned_value & sign_bit) {
        const uint32_t sign_extend_mask = ~ get_mask(bitwidth);
        return (int32_t)(unsigned_value | sign_extend_mask);
    } else {
        return (int32_t)unsigned_value;
    }
}

/**
* @brief 解码 8 位无符号整数
* @param codec 编解码器结构体指针
* @return 解码值
*/
uint8_t Codec_Decode_Uint8(CODEC *codec) {
    return (uint8_t)Codec_Decode_Unsigned(codec, 8);
}

/**
* @brief 解码 16 位无符号整数
* @param codec 编解码器结构体指针
* @return 解码值
*/
uint16_t Codec_Decode_Uint16(CODEC *codec) {
    return (uint16_t)Codec_Decode_Unsigned(codec, 16);
}

/**
* @brief 解码 32 位无符号整数
* @param codec 编解码器结构体指针
* @return 解码值
*/
uint32_t Codec_Decode_Uint32(CODEC *codec) {
    return Codec_Decode_Unsigned(codec, 32);
}

/**
* @brief 解码 8 位有符号整数
* @param codec 编解码器结构体指针
* @return 解码值
*/
int8_t Codec_Decode_Int8(CODEC *codec) {
    return (int8_t)Codec_Decode_Signed(codec, 8);
}

/**
* @brief 解码 16 位有符号整数
* @param codec 编解码器结构体指针
* @return 解码值
*/
int16_t Codec_Decode_Int16(CODEC *codec) {
    return (int16_t)Codec_Decode_Signed(codec, 16);
}

/**
* @brief 解码 32 位有符号整数
* @param codec 编解码器结构体指针
* @return 解码值
*/
int32_t Codec_Decode_Int32(CODEC *codec) {
    return Codec_Decode_Signed(codec, 32);
}

/**
* @brief 向缓冲区编码无符号数据
* @param codec    编解码器结构体指针
* @param value    要编码的无符号值
* @param bitwidth 编码位宽
*/
void Codec_Encode_Unsigned(CODEC *codec, uint32_t value, const uint8_t bitwidth) {
    value = value & get_mask(bitwidth);
    uint8_t bits_remaining = bitwidth;
    while (bits_remaining > 0) {
        const uint8_t bits_available_in_byte = codec->bit_index + 1;
        const uint8_t bits_to_write = MIN(bits_remaining, bits_available_in_byte);

        uint8_t bits_to_encode;
        if (codec->byte_order == Big_Endian) {
            bits_to_encode = (value >> (bits_remaining - bits_to_write)) & get_mask(bits_to_write);
        } else {
            bits_to_encode = (value >> (bitwidth - bits_remaining)) & get_mask(bits_to_write);
        }

        codec->ptr[codec->byte_index] |= bits_to_encode << (codec->bit_index - bits_to_write + 1);

        bits_remaining -= bits_to_write;

        if (codec->bit_index + 1 == bits_to_write) {
            codec->bit_index = 7;
            codec->byte_index++;
        } else {
            codec->bit_index -= bits_to_write;
        }
    }
}

/**
* @brief 向缓冲区编码有符号数据
* @param codec    编解码器结构体指针
* @param value    要编码的有符号值
* @param bitwidth 编码位宽
*/
void Codec_Encode_Signed(CODEC *codec, const int32_t value, const uint8_t bitwidth) {
    Codec_Encode_Unsigned(codec, value & get_mask(bitwidth), bitwidth);
}

/**
* @brief 编码 8 位无符号整数
* @param codec 编解码器结构体指针
* @param value 编码值
*/
void Codec_Encode_Uint8(CODEC *codec, const uint8_t value) {
    Codec_Encode_Unsigned(codec, value, 8);
}

/**
* @brief 编码 16 位无符号整数
* @param codec 编解码器结构体指针
* @param value 编码值
*/
void Codec_Encode_Uint16(CODEC *codec, const uint16_t value) {
    Codec_Encode_Unsigned(codec, value, 16);
}

/**
* @brief 编码 32 位无符号整数
* @param codec 编解码器结构体指针
* @param value 编码值
*/
void Codec_Encode_Uint32(CODEC *codec, const uint32_t value) {
    Codec_Encode_Unsigned(codec, value, 32);
}

/**
* @brief 编码 8 位有符号整数
* @param codec 编解码器结构体指针
* @param value 编码值
*/
void Codec_Encode_Int8(CODEC *codec, const int8_t value) {
    Codec_Encode_Signed(codec, value, 8);
}

/**
* @brief 编码 16 位有符号整数
* @param codec 编解码器结构体指针
* @param value 编码值
*/
void Codec_Encode_Int16(CODEC *codec, const int16_t value) {
    Codec_Encode_Signed(codec, value, 16);
}

/**
* @brief 编码 32 位有符号整数
* @param codec 编解码器结构体指针
* @param value 编码值
*/
void Codec_Encode_Int32(CODEC *codec, const int32_t value) {
    Codec_Encode_Signed(codec, value, 32);
}
