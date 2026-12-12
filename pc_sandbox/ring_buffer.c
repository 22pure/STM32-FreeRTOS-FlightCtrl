/**
 * @file    ring_buffer.c
 * @brief   【等快递前 3 天手写练习主文件】完成下方带有 TODO 的核心逻辑，跑通全部 6 关测试！
 *
 * 编译与运行测试命令（安装 MinGW / w64devkit 后在仓库根目录执行）：
 *   gcc -Wall -Wextra -std=c99 pc_sandbox/ring_buffer.c pc_sandbox/test_ring_buffer.c -o pc_sandbox/test_rb.exe
 *   .\pc_sandbox\test_rb.exe
 */

#include "ring_buffer.h"
#include <string.h>

/* 编译器内存屏障宏：防止编译器将索引更新重排到数据拷贝之前 */
#if defined(__GNUC__) || defined(__clang__)
    #define RB_SMP_BARRIER() __asm__ volatile("" ::: "memory")
#else
    #define RB_SMP_BARRIER() do {} while (0)
#endif

bool rb_is_power_of_two(uint32_t n)
{
    return (n>=2U)&&((n&(n-1U))==0U);
}

bool rb_init(ring_buffer_t *rb, uint8_t *buf, uint32_t capacity)
{
    /* TODO [关卡 1]：
     * 1. 检查 rb、buf 是否为 NULL，以及 capacity 是否满足 rb_is_power_of_two(capacity)
     * 2. 初始化 buf、capacity、mask (capacity - 1)、write_idx = 0、read_idx = 0
     */
    if((rb == NULL)||(buf == NULL)||(!rb_is_power_of_two(capacity))){
        return false;
    }
    rb->buf = buf;
    rb->capacity = capacity;
    rb->mask = capacity - 1U;
    rb->write_idx = 0U;
    rb->read_idx = 0U;
    return true;
}

void rb_reset(ring_buffer_t *rb)
{
    if (rb == NULL) {
        return;
    }
    rb->write_idx = 0;
    rb->read_idx  = 0;
}

uint32_t rb_used(const ring_buffer_t *rb)
{
    /* TODO [关卡 1]：利用无符号单调递增特性返回已用字节数 (write_idx - read_idx) */
    if(rb == NULL){
        return 0U;
    }
    return (rb->write_idx)-(rb->read_idx);
}

uint32_t rb_free(const ring_buffer_t *rb)
{
    /* TODO [关卡 1]：返回剩余可写字节数 (capacity - rb_used(rb)) */
    if(rb == NULL){
        return 0U;
    }
    return (rb->capacity)-rb_used(rb);
}

bool rb_is_empty(const ring_buffer_t *rb)
{
    return rb_used(rb) == 0U;
}

bool rb_is_full(const ring_buffer_t *rb)
{
    return rb_free(rb) == 0U;
}

bool rb_put_byte(ring_buffer_t *rb, uint8_t data)
{
    /* TODO [关卡 2]：
     * 1. 若缓冲区已满，返回 false
     * 2. 将 data 写入 buf[write_idx & mask]
     * 3. 调用 RB_SMP_BARRIER() 后，write_idx 自增 1（注意：不要在这里对 write_idx 取模！）
     */
    if((rb == NULL)||(rb_is_full(rb))){
        return false;
    }
    rb->buf[rb->write_idx & rb->mask] = data;
    RB_SMP_BARRIER();
    rb->write_idx+=1;
    return true;
}

bool rb_get_byte(ring_buffer_t *rb, uint8_t *out_data)
{
    /* TODO [关卡 2]：
     * 1. 检查 out_data 非空且缓冲区非空
     * 2. 从 buf[read_idx & mask] 取出字节赋给 *out_data
     * 3. 调用 RB_SMP_BARRIER() 后，read_idx 自增 1
     */
    if(rb == NULL||out_data == NULL||rb_is_empty(rb)){
        return false;
    }
    *out_data = rb->buf[rb->read_idx & rb->mask];
    RB_SMP_BARRIER();
    rb->read_idx+=1;
    return true;
}

uint32_t rb_write(ring_buffer_t *rb, const uint8_t *data, uint32_t len)
{
    /* TODO [关卡 3 —— 面试核心考点：两段式跨界 memcpy]：
     * 1. 参数校验；若 len == 0 或已满则直接返回 0
     * 2. 计算实际可写长度 to_write = (len < rb_free(rb)) ? len : rb_free(rb)
     * 3. 计算当前物理写偏移 offset = rb->write_idx & rb->mask
     * 4. 计算从 offset 到物理数组末尾的空间 first_chunk = rb->capacity - offset
     *    - 若 to_write <= first_chunk：只需一次 memcpy(&rb->buf[offset], data, to_write)
     *    - 若 to_write >  first_chunk：
     *        第一段写到物理末尾：memcpy(&rb->buf[offset], data, first_chunk)
     *        第二段回绕到物理开头：memcpy(&rb->buf[0], data + first_chunk, to_write - first_chunk)
     * 5. 调用 RB_SMP_BARRIER() 后，rb->write_idx += to_write
     * 6. 返回 to_write
     */
    if(rb == NULL||data == NULL||len == 0){
        return 0U;
    }
    
    uint32_t free_space = rb_free(rb);
    if (free_space == 0U) {
        return 0U;
    }
    uint32_t to_write = (len < free_space) ? len : free_space;//计算实际可写长度
    uint32_t offset = rb->write_idx & rb->mask;///计算物理写偏移,offset代表从第几位可以开始写了
    uint32_t first_chunk = rb->capacity - offset;
    //找到offset的位置，写入可写长度的字节，分两种情况讨论
    if(to_write <= first_chunk){
        memcpy(&rb->buf[offset], data, to_write);
    }//可不转弯写入
    else{
        //写入第一节，还剩to_write-(rb->capacity-offset)没写
        memcpy(&rb->buf[offset], data, first_chunk);
        memcpy(&rb->buf[0], &data[first_chunk], to_write-first_chunk);
    }//需要分两截写入
    RB_SMP_BARRIER();
    rb->write_idx+=to_write;
    return to_write;
}

uint32_t rb_peek(const ring_buffer_t *rb, uint8_t *out, uint32_t len)
{
    /* TODO [关卡 4]：
     * 逻辑与 rb_read 完全对称（同样处理跨末尾两段式 memcpy），但【绝不修改】rb->read_idx！
     * 提示：写好 rb_peek 后，rb_read 甚至可以直接复用 rb_peek 再加上 read_idx += to_read！
     */
    if(rb == NULL||out == NULL||len == 0){
        return 0U;
    }
    uint32_t used_space = rb_used(rb);
    if (used_space == 0U) {
        return 0U;
    }
    uint32_t to_read = (len < used_space) ? len : used_space;//计算实际可读长度
    uint32_t offset = rb->read_idx & rb->mask;///计算物理写偏移,offset代表从第几位可以开始读了
    uint32_t first_chunk = rb->capacity - offset;
    if(to_read<=first_chunk){
        memcpy(out, &rb->buf[offset], to_read);
    }//可不转弯从头读取
    else{
        memcpy(out, &rb->buf[offset], first_chunk);//先读到物理地址最后一位
        memcpy(&out[first_chunk], &rb->buf[0], to_read-first_chunk);
    }//需要分两截读取
    
    return to_read;
}

uint32_t rb_read(ring_buffer_t *rb, uint8_t *out, uint32_t len)
{
    /* TODO [关卡 3 & 4]：
     * 1. 调用或实现两段式读取得到实际读取字节数 to_read
     * 2. 若 to_read > 0，调用 RB_SMP_BARRIER() 后执行 rb->read_idx += to_read
     * 3. 返回 to_read
     */
    uint32_t to_read =  rb_peek(rb, out, len);
    if (to_read > 0)
    {
        RB_SMP_BARRIER();
        rb->read_idx += to_read;
        return to_read;
    }
    return 0;
}
