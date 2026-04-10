
Output/Debug/Exe/demo.elf:     file format elf32-littleriscv


Disassembly of section .init._start:

80003000 <_start>:
#define L(label) .L_start_##label

START_FUNC _start
        .option push
        .option norelax
        lui     gp,     %hi(__global_pointer$)
80003000:	800041b7          	lui	gp,0x80004
        addi    gp, gp, %lo(__global_pointer$)
80003004:	89818193          	addi	gp,gp,-1896 # 80003898 <__global_pointer$>
        lui     tp,     %hi(__thread_pointer$)
80003008:	01200237          	lui	tp,0x1200
        addi    tp, tp, %lo(__thread_pointer$)
8000300c:	05020213          	addi	tp,tp,80 # 1200050 <__SEGGER_RTL_locale_ptr>
        .option pop

        csrw    mstatus, zero
80003010:	30001073          	csrw	mstatus,zero
        csrw    mcause, zero
80003014:	34201073          	csrw	mcause,zero

#ifdef __riscv_flen
    /* Enable FPU */
    li t0, CSR_MSTATUS_FS_MASK
80003018:	6299                	lui	t0,0x6
    csrrs t0, mstatus, t0
8000301a:	3002a2f3          	csrrs	t0,mstatus,t0

    /* Initialize FCSR */
    fscsr zero
8000301e:	00301073          	fscsr	zero
    la t0, _stack_safe
    mv sp, t0
    call _init_ext_ram
#endif

        lui     t0,     %hi(__stack_end__)
80003022:	002402b7          	lui	t0,0x240
        addi    sp, t0, %lo(__stack_end__)
80003026:	00028113          	mv	sp,t0

#ifdef CONFIG_NOT_ENABLE_ICACHE
        call    l1c_ic_disable
#else
        call    l1c_ic_enable
8000302a:	404010ef          	jal	8000442e <l1c_ic_enable>
#endif
#ifdef CONFIG_NOT_ENABLE_DCACHE
        call    l1c_dc_invalidate_all
        call    l1c_dc_disable
#else
        call    l1c_dc_enable
8000302e:	3cc010ef          	jal	800043fa <l1c_dc_enable>
        call    l1c_dc_invalidate_all
80003032:	5ae040ef          	jal	800075e0 <l1c_dc_invalidate_all>

#ifndef __NO_SYSTEM_INIT
        //
        // Call _init
        //
        call    _init
80003036:	0f8040ef          	jal	8000712e <_init>

8000303a <.Lpcrel_hi0>:
        // Call linker init functions which in turn performs the following:
        // * Perform segment init
        // * Perform heap init (if used)
        // * Call constructors of global Objects (if any exist)
        //
        la      s0, __SEGGER_init_table__       // Set table pointer to start of initialization table
8000303a:	8000a437          	lui	s0,0x8000a
8000303e:	f8040413          	addi	s0,s0,-128 # 80009f80 <__SEGGER_RTL_ascii_ctype_map+0x80>

80003042 <.L_start_RunInit>:
L(RunInit):
        lw      a0, (s0)                        // Get next initialization function from table
80003042:	4008                	lw	a0,0(s0)
        add     s0, s0, 4                       // Increment table pointer to point to function arguments
80003044:	0411                	addi	s0,s0,4
        jalr    a0                              // Call initialization function
80003046:	9502                	jalr	a0
        j       L(RunInit)
80003048:	bfed                	j	80003042 <.L_start_RunInit>

8000304a <__SEGGER_init_done>:
        // Time to call main(), the application entry point.
        //

#ifndef NO_CLEANUP_AT_START
    /* clean up */
    call _clean_up
8000304a:	655000ef          	jal	80003e9e <_clean_up>

8000304e <.Lpcrel_hi1>:
    #define HANDLER_S_TRAP irq_handler_s_trap
#endif

#if !defined(USE_NONVECTOR_MODE) || (USE_NONVECTOR_MODE == 0)
    /* Initial machine trap-vector Base */
    la t0, __vector_table
8000304e:	000002b7          	lui	t0,0x0
80003052:	00028293          	mv	t0,t0
    csrw mtvec, t0
80003056:	30529073          	csrw	mtvec,t0
#if defined (USE_S_MODE_IRQ)
    la t0, __vector_s_table
    csrw stvec, t0
#endif
    /* Enable vectored external PLIC interrupt */
    csrsi CSR_MMISC_CTL, 2
8000305a:	7d016073          	csrsi	0x7d0,2

8000305e <start>:
        //
        // In a real embedded application ("Free-standing environment"),
        // main() does not get any arguments,
        // which means it is not necessary to init a0 and a1.
        //
        call    APP_ENTRY_POINT
8000305e:	0ba040ef          	jal	80007118 <reset_handler>
        tail    exit
80003062:	a009                	j	80003064 <exit>

80003064 <exit>:
MARK_FUNC exit
        //
        // In a free-standing environment, if returned from application:
        // Loop forever.
        //
        j       .
80003064:	a001                	j	80003064 <exit>
        la      a1, args
        call    debug_getargs
        li      a0, ARGSSPACE
        la      a1, args
#else
        li      a0, 0
80003066:	4501                	li	a0,0
        li      a1, 0
80003068:	4581                	li	a1,0
#endif

        call    APP_ENTRY_POINT
8000306a:	0ae040ef          	jal	80007118 <reset_handler>
        tail    exit
8000306e:	bfdd                	j	80003064 <exit>

Disassembly of section .text.core_local_mem_to_sys_address:

800034f2 <core_local_mem_to_sys_address>:
#define HPM_CORE0 (0U)
#define HPM_CORE1 (1U)

/* map core local memory(DLM/ILM) to system address */
static inline uint32_t core_local_mem_to_sys_address(uint8_t core_id, uint32_t addr)
{
800034f2:	1141                	addi	sp,sp,-16
800034f4:	87aa                	mv	a5,a0
800034f6:	c42e                	sw	a1,8(sp)
800034f8:	00f107a3          	sb	a5,15(sp)
    (void) core_id;
    return addr;
800034fc:	47a2                	lw	a5,8(sp)
}
800034fe:	853e                	mv	a0,a5
80003500:	0141                	addi	sp,sp,16
80003502:	8082                	ret

Disassembly of section .text.trgm_output_config:

80003a04 <trgm_output_config>:
 * @param[in] ptr TRGM base address
 * @param[in] output Target output
 * @param[in] config Pointer to output configuration
 */
static inline void trgm_output_config(TRGM_Type *ptr, uint8_t output, trgm_output_t *config)
{
80003a04:	1141                	addi	sp,sp,-16
80003a06:	c62a                	sw	a0,12(sp)
80003a08:	87ae                	mv	a5,a1
80003a0a:	c232                	sw	a2,4(sp)
80003a0c:	00f105a3          	sb	a5,11(sp)
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a10:	4792                	lw	a5,4(sp)
80003a12:	0087c783          	lbu	a5,8(a5)
80003a16:	86be                	mv	a3,a5
                        | (config->type & TRGM_TRGOCFG_FEDG2PEN_MASK)
80003a18:	4792                	lw	a5,4(sp)
80003a1a:	43d8                	lw	a4,4(a5)
80003a1c:	000207b7          	lui	a5,0x20
80003a20:	8ff9                	and	a5,a5,a4
80003a22:	00f6e733          	or	a4,a3,a5
                        | (config->type & TRGM_TRGOCFG_REDG2PEN_MASK)
80003a26:	4792                	lw	a5,4(sp)
80003a28:	43d4                	lw	a3,4(a5)
80003a2a:	67c1                	lui	a5,0x10
80003a2c:	8ff5                	and	a5,a5,a3
80003a2e:	00f766b3          	or	a3,a4,a5
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003a32:	4792                	lw	a5,4(sp)
80003a34:	0007c783          	lbu	a5,0(a5) # 10000 <__AHB_SRAM_segment_size__+0x8000>
80003a38:	01279713          	slli	a4,a5,0x12
80003a3c:	000407b7          	lui	a5,0x40
80003a40:	8f7d                	and	a4,a4,a5
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a42:	00b14783          	lbu	a5,11(sp)
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003a46:	8f55                	or	a4,a4,a3
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003a48:	46b2                	lw	a3,12(sp)
80003a4a:	40078793          	addi	a5,a5,1024 # 40400 <__DLM_segment_size__+0x400>
80003a4e:	078a                	slli	a5,a5,0x2
80003a50:	97b6                	add	a5,a5,a3
80003a52:	c398                	sw	a4,0(a5)
}
80003a54:	0001                	nop
80003a56:	0141                	addi	sp,sp,16
80003a58:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80003a5a <pwmv2_shadow_register_unlock>:
 * @brief unlock all shadow register
 *
 * @param[in] pwm_x PWM base address, HPM_PWMx(x=0..n)
 */
static inline void pwmv2_shadow_register_unlock(PWMV2_Type *pwm_x)
{
80003a5a:	1141                	addi	sp,sp,-16
80003a5c:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80003a5e:	47b2                	lw	a5,12(sp)
80003a60:	b0382737          	lui	a4,0xb0382
80003a64:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80003a68:	c398                	sw	a4,0(a5)
}
80003a6a:	0001                	nop
80003a6c:	0141                	addi	sp,sp,16
80003a6e:	8082                	ret

Disassembly of section .text.pwmv2_set_trigout_cmp_index:

80003a70 <pwmv2_set_trigout_cmp_index>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param trigmux_chn @ref pwm_channel_t
 * @param cmp_index cmp index
 */
static inline void pwmv2_set_trigout_cmp_index(PWMV2_Type *pwm_x, pwm_channel_t trigmux_chn, uint8_t cmp_index)
{
80003a70:	1141                	addi	sp,sp,-16
80003a72:	c62a                	sw	a0,12(sp)
80003a74:	87ae                	mv	a5,a1
80003a76:	8732                	mv	a4,a2
80003a78:	00f105a3          	sb	a5,11(sp)
80003a7c:	87ba                	mv	a5,a4
80003a7e:	00f10523          	sb	a5,10(sp)
    pwm_x->TRIGGER_CFG[trigmux_chn] = (pwm_x->TRIGGER_CFG[trigmux_chn] & ~PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_MASK) | PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_SET(cmp_index);
80003a82:	00b14783          	lbu	a5,11(sp)
80003a86:	4732                	lw	a4,12(sp)
80003a88:	06078793          	addi	a5,a5,96
80003a8c:	078a                	slli	a5,a5,0x2
80003a8e:	97ba                	add	a5,a5,a4
80003a90:	439c                	lw	a5,0(a5)
80003a92:	fe07f693          	andi	a3,a5,-32
80003a96:	00a14783          	lbu	a5,10(sp)
80003a9a:	01f7f713          	andi	a4,a5,31
80003a9e:	00b14783          	lbu	a5,11(sp)
80003aa2:	8f55                	or	a4,a4,a3
80003aa4:	46b2                	lw	a3,12(sp)
80003aa6:	06078793          	addi	a5,a5,96
80003aaa:	078a                	slli	a5,a5,0x2
80003aac:	97b6                	add	a5,a5,a3
80003aae:	c398                	sw	a4,0(a5)
}
80003ab0:	0001                	nop
80003ab2:	0141                	addi	sp,sp,16
80003ab4:	8082                	ret

Disassembly of section .text.pwmv2_disable_software_force:

80003ab6 <pwmv2_disable_software_force>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param chn @ref pwm_channel_t
 */
static inline void pwmv2_disable_software_force(PWMV2_Type *pwm_x, pwm_channel_t chn)
{
80003ab6:	1141                	addi	sp,sp,-16
80003ab8:	c62a                	sw	a0,12(sp)
80003aba:	87ae                	mv	a5,a1
80003abc:	00f105a3          	sb	a5,11(sp)
    pwm_x->GLB_CTRL &= ~(PWMV2_GLB_CTRL_SW_FORCE_SET((1 << chn)));
80003ac0:	47b2                	lw	a5,12(sp)
80003ac2:	1f07a703          	lw	a4,496(a5)
80003ac6:	00b14783          	lbu	a5,11(sp)
80003aca:	4685                	li	a3,1
80003acc:	00f697b3          	sll	a5,a3,a5
80003ad0:	01079693          	slli	a3,a5,0x10
80003ad4:	00ff07b7          	lui	a5,0xff0
80003ad8:	8ff5                	and	a5,a5,a3
80003ada:	fff7c793          	not	a5,a5
80003ade:	8f7d                	and	a4,a4,a5
80003ae0:	47b2                	lw	a5,12(sp)
80003ae2:	1ee7a823          	sw	a4,496(a5) # ff01f0 <__DLM_segment_end__+0xdb01f0>
}
80003ae6:	0001                	nop
80003ae8:	0141                	addi	sp,sp,16
80003aea:	8082                	ret

Disassembly of section .text.pwmv2_counter_select_data_offset_from_shadow_value:

80003aec <pwmv2_counter_select_data_offset_from_shadow_value>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 * @param index shadow index
 */
static inline void pwmv2_counter_select_data_offset_from_shadow_value(PWMV2_Type *pwm_x, pwm_counter_t counter, uint8_t index)
{
80003aec:	1141                	addi	sp,sp,-16
80003aee:	c62a                	sw	a0,12(sp)
80003af0:	87ae                	mv	a5,a1
80003af2:	8732                	mv	a4,a2
80003af4:	00f105a3          	sb	a5,11(sp)
80003af8:	87ba                	mv	a5,a4
80003afa:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG1 = (pwm_x->CNT[counter].CFG1 & ~PWMV2_CNT_CFG1_CNT_IN_OFF_MASK) | PWMV2_CNT_CFG1_CNT_IN_OFF_SET(index);
80003afe:	00b14783          	lbu	a5,11(sp)
80003b02:	4732                	lw	a4,12(sp)
80003b04:	05078793          	addi	a5,a5,80
80003b08:	0792                	slli	a5,a5,0x4
80003b0a:	97ba                	add	a5,a5,a4
80003b0c:	43dc                	lw	a5,4(a5)
80003b0e:	fe07f693          	andi	a3,a5,-32
80003b12:	00a14783          	lbu	a5,10(sp)
80003b16:	01f7f713          	andi	a4,a5,31
80003b1a:	00b14783          	lbu	a5,11(sp)
80003b1e:	8f55                	or	a4,a4,a3
80003b20:	46b2                	lw	a3,12(sp)
80003b22:	05078793          	addi	a5,a5,80
80003b26:	0792                	slli	a5,a5,0x4
80003b28:	97b6                	add	a5,a5,a3
80003b2a:	c3d8                	sw	a4,4(a5)
}
80003b2c:	0001                	nop
80003b2e:	0141                	addi	sp,sp,16
80003b30:	8082                	ret

Disassembly of section .text.pwmv2_counter_burst_disable:

80003b32 <pwmv2_counter_burst_disable>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_counter_burst_disable(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003b32:	1141                	addi	sp,sp,-16
80003b34:	c62a                	sw	a0,12(sp)
80003b36:	87ae                	mv	a5,a1
80003b38:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT[counter].CFG3 |= PWMV2_CNT_CFG3_CNT_BURST_MASK;
80003b3c:	00b14783          	lbu	a5,11(sp)
80003b40:	4732                	lw	a4,12(sp)
80003b42:	05078793          	addi	a5,a5,80
80003b46:	0792                	slli	a5,a5,0x4
80003b48:	97ba                	add	a5,a5,a4
80003b4a:	47d4                	lw	a3,12(a5)
80003b4c:	00b14783          	lbu	a5,11(sp)
80003b50:	6741                	lui	a4,0x10
80003b52:	177d                	addi	a4,a4,-1 # ffff <__AHB_SRAM_segment_size__+0x7fff>
80003b54:	8f55                	or	a4,a4,a3
80003b56:	46b2                	lw	a3,12(sp)
80003b58:	05078793          	addi	a5,a5,80
80003b5c:	0792                	slli	a5,a5,0x4
80003b5e:	97b6                	add	a5,a5,a3
80003b60:	c7d8                	sw	a4,12(a5)
}
80003b62:	0001                	nop
80003b64:	0141                	addi	sp,sp,16
80003b66:	8082                	ret

Disassembly of section .text.pwmv2_disable_counter:

80003b68 <pwmv2_disable_counter>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_disable_counter(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003b68:	1141                	addi	sp,sp,-16
80003b6a:	c62a                	sw	a0,12(sp)
80003b6c:	87ae                	mv	a5,a1
80003b6e:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET((1 << counter));
80003b72:	47b2                	lw	a5,12(sp)
80003b74:	5407a703          	lw	a4,1344(a5)
80003b78:	00b14783          	lbu	a5,11(sp)
80003b7c:	4685                	li	a3,1
80003b7e:	00f697b3          	sll	a5,a3,a5
80003b82:	8bbd                	andi	a5,a5,15
80003b84:	fff7c793          	not	a5,a5
80003b88:	8f7d                	and	a4,a4,a5
80003b8a:	47b2                	lw	a5,12(sp)
80003b8c:	54e7a023          	sw	a4,1344(a5)
}
80003b90:	0001                	nop
80003b92:	0141                	addi	sp,sp,16
80003b94:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80003b96 <pwmv2_select_cmp_source>:
 * @param cmp_index cmp index
 * @param cmp_sel @ref pwm_cmp_source_t
 * @param index source index
 */
static inline void pwmv2_select_cmp_source(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_cmp_source_t cmp_sel, uint8_t index)
{
80003b96:	1141                	addi	sp,sp,-16
80003b98:	c62a                	sw	a0,12(sp)
80003b9a:	87ae                	mv	a5,a1
80003b9c:	8736                	mv	a4,a3
80003b9e:	00f105a3          	sb	a5,11(sp)
80003ba2:	87b2                	mv	a5,a2
80003ba4:	00f10523          	sb	a5,10(sp)
80003ba8:	87ba                	mv	a5,a4
80003baa:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
80003bae:	00b14783          	lbu	a5,11(sp)
80003bb2:	4732                	lw	a4,12(sp)
80003bb4:	08078793          	addi	a5,a5,128
80003bb8:	0792                	slli	a5,a5,0x4
80003bba:	97ba                	add	a5,a5,a4
80003bbc:	4398                	lw	a4,0(a5)
80003bbe:	ffc107b7          	lui	a5,0xffc10
80003bc2:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
80003bc4:	00f776b3          	and	a3,a4,a5
80003bc8:	00a14703          	lbu	a4,10(sp)
80003bcc:	00914783          	lbu	a5,9(sp)
80003bd0:	97ba                	add	a5,a5,a4
80003bd2:	01079713          	slli	a4,a5,0x10
80003bd6:	003f07b7          	lui	a5,0x3f0
80003bda:	8f7d                	and	a4,a4,a5
80003bdc:	00b14783          	lbu	a5,11(sp)
80003be0:	8f55                	or	a4,a4,a3
80003be2:	46b2                	lw	a3,12(sp)
80003be4:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80003be8:	0792                	slli	a5,a5,0x4
80003bea:	97b6                	add	a5,a5,a3
80003bec:	c398                	sw	a4,0(a5)
}
80003bee:	0001                	nop
80003bf0:	0141                	addi	sp,sp,16
80003bf2:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80003bf4 <pwmv2_cmp_select_counter>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param cmp_index cmp index
 * @param counter_index @ref pwm_counter_t
 */
static inline void pwmv2_cmp_select_counter(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_counter_t counter_index)
{
80003bf4:	1141                	addi	sp,sp,-16
80003bf6:	c62a                	sw	a0,12(sp)
80003bf8:	87ae                	mv	a5,a1
80003bfa:	8732                	mv	a4,a2
80003bfc:	00f105a3          	sb	a5,11(sp)
80003c00:	87ba                	mv	a5,a4
80003c02:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80003c06:	00b14703          	lbu	a4,11(sp)
80003c0a:	47bd                	li	a5,15
80003c0c:	02e7fc63          	bgeu	a5,a4,80003c44 <.L21>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80003c10:	00b14783          	lbu	a5,11(sp)
80003c14:	4732                	lw	a4,12(sp)
80003c16:	08078793          	addi	a5,a5,128
80003c1a:	0792                	slli	a5,a5,0x4
80003c1c:	97ba                	add	a5,a5,a4
80003c1e:	4398                	lw	a4,0(a5)
80003c20:	77d1                	lui	a5,0xffff4
80003c22:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80003c24:	00f776b3          	and	a3,a4,a5
80003c28:	00a14783          	lbu	a5,10(sp)
80003c2c:	07ba                	slli	a5,a5,0xe
80003c2e:	0807c733          	zext.h	a4,a5
80003c32:	00b14783          	lbu	a5,11(sp)
80003c36:	8f55                	or	a4,a4,a3
80003c38:	46b2                	lw	a3,12(sp)
80003c3a:	08078793          	addi	a5,a5,128
80003c3e:	0792                	slli	a5,a5,0x4
80003c40:	97b6                	add	a5,a5,a3
80003c42:	c398                	sw	a4,0(a5)

80003c44 <.L21>:
    }
}
80003c44:	0001                	nop
80003c46:	0141                	addi	sp,sp,16
80003c48:	8082                	ret

Disassembly of section .text.adc16_init_pmt_dma:

80003c4a <adc16_init_pmt_dma>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] addr A start address of DMA write operation.
 */
static inline void adc16_init_pmt_dma(ADC16_Type *ptr, uint32_t addr)
{
80003c4a:	1141                	addi	sp,sp,-16
80003c4c:	c62a                	sw	a0,12(sp)
80003c4e:	c42e                	sw	a1,8(sp)
    ptr->TRG_DMA_ADDR = addr & ADC16_TRG_DMA_ADDR_TRG_DMA_ADDR_MASK;
80003c50:	47a2                	lw	a5,8(sp)
80003c52:	ffc7f713          	andi	a4,a5,-4
80003c56:	47b2                	lw	a5,12(sp)
80003c58:	db98                	sw	a4,48(a5)
}
80003c5a:	0001                	nop
80003c5c:	0141                	addi	sp,sp,16
80003c5e:	8082                	ret

Disassembly of section .text.init_trigger_mux:

80003c60 <init_trigger_mux>:

/* =======================================================
 * 2. ADC 采样与触发矩阵初始化
 * ======================================================= */
void init_trigger_mux(TRGM_Type * ptr)
{
80003c60:	7179                	addi	sp,sp,-48
80003c62:	d606                	sw	ra,44(sp)
80003c64:	c62a                	sw	a0,12(sp)
    trgm_output_t trgm_output_cfg;
    trgm_output_cfg.invert = false;
80003c66:	00010a23          	sb	zero,20(sp)
    trgm_output_cfg.type   = trgm_output_same_as_input;
80003c6a:	cc02                	sw	zero,24(sp)
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
80003c6c:	04800793          	li	a5,72
80003c70:	00f10e23          	sb	a5,28(sp)
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
80003c74:	085c                	addi	a5,sp,20
80003c76:	863e                	mv	a2,a5
80003c78:	03400593          	li	a1,52
80003c7c:	4532                	lw	a0,12(sp)
80003c7e:	3359                	jal	80003a04 <trgm_output_config>
}
80003c80:	0001                	nop
80003c82:	50b2                	lw	ra,44(sp)
80003c84:	6145                	addi	sp,sp,48
80003c86:	8082                	ret

Disassembly of section .text.init_trigger_cfg:

80003c88 <init_trigger_cfg>:

void init_trigger_cfg(uint8_t trig_ch, bool inten)
{
80003c88:	7139                	addi	sp,sp,-64
80003c8a:	de06                	sw	ra,60(sp)
80003c8c:	87aa                	mv	a5,a0
80003c8e:	872e                	mv	a4,a1
80003c90:	00f107a3          	sb	a5,15(sp)
80003c94:	87ba                	mv	a5,a4
80003c96:	00f10723          	sb	a5,14(sp)
    adc_pmt_config_t pmt_cfg;
    pmt_cfg.module = BOARD_BLDC_ADC_MODULE;
80003c9a:	4789                	li	a5,2
80003c9c:	00f10e23          	sb	a5,28(sp)
    pmt_cfg.config.adc12.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc12.inten[0] = inten;
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
#else
    pmt_cfg.config.adc16.trig_ch   = trig_ch;
80003ca0:	00f14783          	lbu	a5,15(sp)
80003ca4:	02f10623          	sb	a5,44(sp)
    pmt_cfg.config.adc16.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
80003ca8:	4785                	li	a5,1
80003caa:	02f106a3          	sb	a5,45(sp)
    pmt_cfg.config.adc16.inten[0] = inten;
80003cae:	00e14783          	lbu	a5,14(sp)
80003cb2:	02f10223          	sb	a5,36(sp)
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
80003cb6:	47a9                	li	a5,10
80003cb8:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003cbc:	f01047b7          	lui	a5,0xf0104
80003cc0:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003cc2:	087c                	addi	a5,sp,28
80003cc4:	853e                	mv	a0,a5
80003cc6:	73b020ef          	jal	80006c00 <hpm_adc_set_preempt_config>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
#else
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
80003cca:	47b9                	li	a5,14
80003ccc:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003cd0:	f01007b7          	lui	a5,0xf0100
80003cd4:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003cd6:	087c                	addi	a5,sp,28
80003cd8:	853e                	mv	a0,a5
80003cda:	727020ef          	jal	80006c00 <hpm_adc_set_preempt_config>
}
80003cde:	0001                	nop
80003ce0:	50f2                	lw	ra,60(sp)
80003ce2:	6121                	addi	sp,sp,64
80003ce4:	8082                	ret

Disassembly of section .text.adc_init:

80003ce6 <adc_init>:

void adc_init(void)
{
80003ce6:	7139                	addi	sp,sp,-64
80003ce8:	de06                	sw	ra,60(sp)
    adc_config_t cfg;
    adc_channel_config_t ch_cfg;
    cfg.module = BOARD_BLDC_ADC_MODULE;
80003cea:	4789                	li	a5,2
80003cec:	00f10e23          	sb	a5,28(sp)
    hpm_adc_init_default_config(&cfg);
80003cf0:	087c                	addi	a5,sp,28
80003cf2:	853e                	mv	a0,a5
80003cf4:	62d020ef          	jal	80006b20 <hpm_adc_init_default_config>
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#else
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
80003cf8:	4585                	li	a1,1
80003cfa:	f0100537          	lui	a0,0xf0100
80003cfe:	277000ef          	jal	80004774 <board_init_adc_clock>
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
80003d02:	4585                	li	a1,1
80003d04:	f0104537          	lui	a0,0xf0104
80003d08:	26d000ef          	jal	80004774 <board_init_adc_clock>
    cfg.config.adc16.res            = adc16_res_16_bits;
80003d0c:	47d5                	li	a5,21
80003d0e:	02f10223          	sb	a5,36(sp)
    cfg.config.adc16.conv_mode      = adc16_conv_mode_preemption;
80003d12:	478d                	li	a5,3
80003d14:	02f102a3          	sb	a5,37(sp)
    cfg.config.adc16.adc_clk_div    = adc16_clock_divider_4;
80003d18:	4791                	li	a5,4
80003d1a:	d43e                	sw	a5,40(sp)
    cfg.config.adc16.sel_sync_ahb   = false;
80003d1c:	02010723          	sb	zero,46(sp)
    cfg.config.adc16.adc_ahb_en = true;
80003d20:	4785                	li	a5,1
80003d22:	02f107a3          	sb	a5,47(sp)

    cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003d26:	f01007b7          	lui	a5,0xf0100
80003d2a:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003d2c:	087c                	addi	a5,sp,28
80003d2e:	853e                	mv	a0,a5
80003d30:	651020ef          	jal	80006b80 <hpm_adc_init>
    cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003d34:	f01047b7          	lui	a5,0xf0104
80003d38:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003d3a:	087c                	addi	a5,sp,28
80003d3c:	853e                	mv	a0,a5
80003d3e:	643020ef          	jal	80006b80 <hpm_adc_init>
#endif

    ch_cfg.module = BOARD_BLDC_ADC_MODULE;
80003d42:	4789                	li	a5,2
80003d44:	00f10423          	sb	a5,8(sp)
    hpm_adc_init_channel_default_config(&ch_cfg);
80003d48:	003c                	addi	a5,sp,8
80003d4a:	853e                	mv	a0,a5
80003d4c:	605020ef          	jal	80006b50 <hpm_adc_init_channel_default_config>
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#else
    ch_cfg.config.adc16_ch.sample_cycle  = 20;
80003d50:	47d1                	li	a5,20
80003d52:	cc3e                	sw	a5,24(sp)
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_U_BASE;
80003d54:	f01007b7          	lui	a5,0xf0100
80003d58:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_U;
80003d5a:	47b9                	li	a5,14
80003d5c:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003d60:	003c                	addi	a5,sp,8
80003d62:	853e                	mv	a0,a5
80003d64:	65d020ef          	jal	80006bc0 <hpm_adc_channel_init>
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_V_BASE;
80003d68:	f01047b7          	lui	a5,0xf0104
80003d6c:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_V;
80003d6e:	47a9                	li	a5,10
80003d70:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003d74:	003c                	addi	a5,sp,8
80003d76:	853e                	mv	a0,a5
80003d78:	649020ef          	jal	80006bc0 <hpm_adc_channel_init>
#endif

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
80003d7c:	f047c537          	lui	a0,0xf047c
80003d80:	35c5                	jal	80003c60 <init_trigger_mux>
    init_trigger_cfg(BOARD_BLDC_ADC_TRG, false); // 关闭中断，依靠 DMA
80003d82:	4581                	li	a1,0
80003d84:	4501                	li	a0,0
80003d86:	3709                	jal	80003c88 <init_trigger_cfg>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC16
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_TRG);
80003d88:	4581                	li	a1,0
80003d8a:	f0100537          	lui	a0,0xf0100
80003d8e:	785040ef          	jal	80008d12 <adc16_enable_pmt_queue>
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_V_BASE, BOARD_BLDC_ADC_TRG);
80003d92:	4581                	li	a1,0
80003d94:	f0104537          	lui	a0,0xf0104
80003d98:	77b040ef          	jal	80008d12 <adc16_enable_pmt_queue>
#endif

    hpm_adc_init_pmt_dma(&hpm_adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
80003d9c:	002007b7          	lui	a5,0x200
80003da0:	00078793          	mv	a5,a5
80003da4:	85be                	mv	a1,a5
80003da6:	4501                	li	a0,0
80003da8:	f4aff0ef          	jal	800034f2 <core_local_mem_to_sys_address>
80003dac:	87aa                	mv	a5,a0
80003dae:	85be                	mv	a1,a5
80003db0:	012007b7          	lui	a5,0x1200
80003db4:	04078513          	addi	a0,a5,64 # 1200040 <hpm_adc_u>
80003db8:	689020ef          	jal	80006c40 <hpm_adc_init_pmt_dma>
    hpm_adc_init_pmt_dma(&hpm_adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));
80003dbc:	002007b7          	lui	a5,0x200
80003dc0:	0c078793          	addi	a5,a5,192 # 2000c0 <adc_buff+0xc0>
80003dc4:	85be                	mv	a1,a5
80003dc6:	4501                	li	a0,0
80003dc8:	f2aff0ef          	jal	800034f2 <core_local_mem_to_sys_address>
80003dcc:	87aa                	mv	a5,a0
80003dce:	85be                	mv	a1,a5
80003dd0:	012007b7          	lui	a5,0x1200
80003dd4:	03878513          	addi	a0,a5,56 # 1200038 <hpm_adc_v>
80003dd8:	669020ef          	jal	80006c40 <hpm_adc_init_pmt_dma>
}
80003ddc:	0001                	nop
80003dde:	50f2                	lw	ra,60(sp)
80003de0:	6121                	addi	sp,sp,64
80003de2:	8082                	ret

Disassembly of section .text.motor_adc_midpoint:

80003de4 <motor_adc_midpoint>:

// 采集 ADC 零点偏移量
void motor_adc_midpoint(void)
{
80003de4:	1101                	addi	sp,sp,-32
80003de6:	ce06                	sw	ra,28(sp)
    uint32_t adc_u_sum = 0;
80003de8:	c602                	sw	zero,12(sp)
    uint32_t adc_v_sum = 0;
80003dea:	c402                	sw	zero,8(sp)
    uint32_t times = 0;
80003dec:	c202                	sw	zero,4(sp)

    printf("Calibrating ADC Midpoint...\n");
80003dee:	87818513          	addi	a0,gp,-1928 # 80003110 <.LC1>
80003df2:	565010ef          	jal	80005b56 <printf>

80003df6 <.L53>:
    do {
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003df6:	002007b7          	lui	a5,0x200
80003dfa:	00078793          	mv	a5,a5
80003dfe:	439c                	lw	a5,0(a5)
80003e00:	0047d713          	srli	a4,a5,0x4
80003e04:	6785                	lui	a5,0x1
80003e06:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003e08:	8ff9                	and	a5,a5,a4
80003e0a:	4732                	lw	a4,12(sp)
80003e0c:	97ba                	add	a5,a5,a4
80003e0e:	c63e                	sw	a5,12(sp)
        adc_v_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[1][BOARD_BLDC_ADC_TRG*4]);
80003e10:	002007b7          	lui	a5,0x200
80003e14:	00078793          	mv	a5,a5
80003e18:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80003e1c:	0047d713          	srli	a4,a5,0x4
80003e20:	6785                	lui	a5,0x1
80003e22:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003e24:	8ff9                	and	a5,a5,a4
80003e26:	4722                	lw	a4,8(sp)
80003e28:	97ba                	add	a5,a5,a4
80003e2a:	c43e                	sw	a5,8(sp)
        times++;
80003e2c:	4792                	lw	a5,4(sp)
80003e2e:	0785                	addi	a5,a5,1
80003e30:	c23e                	sw	a5,4(sp)
        board_delay_ms(1);
80003e32:	4505                	li	a0,1
80003e34:	2fb030ef          	jal	8000792e <board_delay_ms>
        if (times >= CURRENT_SET_TIME_MS) {
80003e38:	4712                	lw	a4,4(sp)
80003e3a:	0c700793          	li	a5,199
80003e3e:	00e7e363          	bltu	a5,a4,80003e44 <.L55>
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003e42:	bf55                	j	80003df6 <.L53>

80003e44 <.L55>:
            break;
80003e44:	0001                	nop
        }
    } while (1);
    adc_u_midpoint = adc_u_sum / CURRENT_SET_TIME_MS;
80003e46:	4732                	lw	a4,12(sp)
80003e48:	51eb87b7          	lui	a5,0x51eb8
80003e4c:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003e50:	02f737b3          	mulhu	a5,a4,a5
80003e54:	0067d713          	srli	a4,a5,0x6
80003e58:	002007b7          	lui	a5,0x200
80003e5c:	24e7a023          	sw	a4,576(a5) # 200240 <adc_u_midpoint>
    adc_v_midpoint = adc_v_sum / CURRENT_SET_TIME_MS;
80003e60:	4722                	lw	a4,8(sp)
80003e62:	51eb87b7          	lui	a5,0x51eb8
80003e66:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003e6a:	02f737b3          	mulhu	a5,a4,a5
80003e6e:	0067d713          	srli	a4,a5,0x6
80003e72:	002007b7          	lui	a5,0x200
80003e76:	24e7a223          	sw	a4,580(a5) # 200244 <adc_v_midpoint>
    printf("ADC Calibration Done: U_mid = %d, V_mid = %d\n", adc_u_midpoint, adc_v_midpoint);
80003e7a:	002007b7          	lui	a5,0x200
80003e7e:	2407a703          	lw	a4,576(a5) # 200240 <adc_u_midpoint>
80003e82:	002007b7          	lui	a5,0x200
80003e86:	2447a783          	lw	a5,580(a5) # 200244 <adc_v_midpoint>
80003e8a:	863e                	mv	a2,a5
80003e8c:	85ba                	mv	a1,a4
80003e8e:	89818513          	addi	a0,gp,-1896 # 80003130 <.LC2>
80003e92:	4c5010ef          	jal	80005b56 <printf>
}
80003e96:	0001                	nop
80003e98:	40f2                	lw	ra,28(sp)
80003e9a:	6105                	addi	sp,sp,32
80003e9c:	8082                	ret

Disassembly of section .text._clean_up:

80003e9e <_clean_up>:
#define MAIN_ENTRY main
#endif
extern int MAIN_ENTRY(void);

__attribute__((weak)) void _clean_up(void)
{
80003e9e:	7139                	addi	sp,sp,-64

80003ea0 <.LBB18>:
 * @brief   Disable IRQ from interrupt controller
 *
 */
ATTR_ALWAYS_INLINE static inline void disable_irq_from_intc(void)
{
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
80003ea0:	28b01793          	bseti	a5,zero,0xb
80003ea4:	3047b073          	csrc	mie,a5
}
80003ea8:	0001                	nop
80003eaa:	da02                	sw	zero,52(sp)
80003eac:	d802                	sw	zero,48(sp)
80003eae:	e40007b7          	lui	a5,0xe4000
80003eb2:	d63e                	sw	a5,44(sp)
80003eb4:	57d2                	lw	a5,52(sp)
80003eb6:	d43e                	sw	a5,40(sp)
80003eb8:	57c2                	lw	a5,48(sp)
80003eba:	d23e                	sw	a5,36(sp)

80003ebc <.LBB20>:
                                                           uint32_t target,
                                                           uint32_t threshold)
{
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
            HPM_PLIC_THRESHOLD_OFFSET +
            (target << HPM_PLIC_THRESHOLD_SHIFT_PER_TARGET));
80003ebc:	57a2                	lw	a5,40(sp)
80003ebe:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_THRESHOLD_OFFSET +
80003ec2:	57b2                	lw	a5,44(sp)
80003ec4:	973e                	add	a4,a4,a5
80003ec6:	002007b7          	lui	a5,0x200
80003eca:	97ba                	add	a5,a5,a4
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
80003ecc:	d03e                	sw	a5,32(sp)
    *threshold_ptr = threshold;
80003ece:	5782                	lw	a5,32(sp)
80003ed0:	5712                	lw	a4,36(sp)
80003ed2:	c398                	sw	a4,0(a5)
}
80003ed4:	0001                	nop

80003ed6 <.LBE22>:
 * @param[in] threshold Threshold of IRQ can be serviced
 */
ATTR_ALWAYS_INLINE static inline void intc_set_threshold(uint32_t target, uint32_t threshold)
{
    __plic_set_threshold(HPM_PLIC_BASE, target, threshold);
}
80003ed6:	0001                	nop

80003ed8 <.LBB24>:
    /* clean up plic, it will help while debugging */
    disable_irq_from_intc();
    intc_m_set_threshold(0);
    for (uint32_t irq = 0; irq < 128; irq++) {
80003ed8:	de02                	sw	zero,60(sp)
80003eda:	a82d                	j	80003f14 <.L2>

80003edc <.L3>:
80003edc:	ce02                	sw	zero,28(sp)
80003ede:	57f2                	lw	a5,60(sp)
80003ee0:	cc3e                	sw	a5,24(sp)
80003ee2:	e40007b7          	lui	a5,0xe4000
80003ee6:	ca3e                	sw	a5,20(sp)
80003ee8:	47f2                	lw	a5,28(sp)
80003eea:	c83e                	sw	a5,16(sp)
80003eec:	47e2                	lw	a5,24(sp)
80003eee:	c63e                	sw	a5,12(sp)

80003ef0 <.LBB25>:
                                                          uint32_t target,
                                                          uint32_t irq)
{
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
            HPM_PLIC_CLAIM_OFFSET +
            (target << HPM_PLIC_CLAIM_SHIFT_PER_TARGET));
80003ef0:	47c2                	lw	a5,16(sp)
80003ef2:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_CLAIM_OFFSET +
80003ef6:	47d2                	lw	a5,20(sp)
80003ef8:	973e                	add	a4,a4,a5
80003efa:	002007b7          	lui	a5,0x200
80003efe:	0791                	addi	a5,a5,4 # 200004 <adc_buff+0x4>
80003f00:	97ba                	add	a5,a5,a4
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
80003f02:	c43e                	sw	a5,8(sp)
    *claim_addr = irq;
80003f04:	47a2                	lw	a5,8(sp)
80003f06:	4732                	lw	a4,12(sp)
80003f08:	c398                	sw	a4,0(a5)
}
80003f0a:	0001                	nop

80003f0c <.LBE27>:
 *
 */
ATTR_ALWAYS_INLINE static inline void intc_complete_irq(uint32_t target, uint32_t irq)
{
    __plic_complete_irq(HPM_PLIC_BASE, target, irq);
}
80003f0c:	0001                	nop

80003f0e <.LBE25>:
80003f0e:	57f2                	lw	a5,60(sp)
80003f10:	0785                	addi	a5,a5,1
80003f12:	de3e                	sw	a5,60(sp)

80003f14 <.L2>:
80003f14:	5772                	lw	a4,60(sp)
80003f16:	07f00793          	li	a5,127
80003f1a:	fce7f1e3          	bgeu	a5,a4,80003edc <.L3>

80003f1e <.LBB29>:
        intc_m_complete_irq(irq);
    }
    /* clear any bits left in plic enable register */
    for (uint32_t i = 0; i < 4; i++) {
80003f1e:	dc02                	sw	zero,56(sp)
80003f20:	a821                	j	80003f38 <.L4>

80003f22 <.L5>:
        *(volatile uint32_t *)(HPM_PLIC_BASE + HPM_PLIC_ENABLE_OFFSET + (i << 2)) = 0;
80003f22:	57e2                	lw	a5,56(sp)
80003f24:	00279713          	slli	a4,a5,0x2
80003f28:	e40027b7          	lui	a5,0xe4002
80003f2c:	97ba                	add	a5,a5,a4
80003f2e:	0007a023          	sw	zero,0(a5) # e4002000 <__FLASH_segment_end__+0x63002000>
    for (uint32_t i = 0; i < 4; i++) {
80003f32:	57e2                	lw	a5,56(sp)
80003f34:	0785                	addi	a5,a5,1
80003f36:	dc3e                	sw	a5,56(sp)

80003f38 <.L4>:
80003f38:	5762                	lw	a4,56(sp)
80003f3a:	478d                	li	a5,3
80003f3c:	fee7f3e3          	bgeu	a5,a4,80003f22 <.L5>

80003f40 <.LBE29>:
    }
}
80003f40:	0001                	nop
80003f42:	0001                	nop
80003f44:	6121                	addi	sp,sp,64
80003f46:	8082                	ret

Disassembly of section .text.syscall_handler:

80003f48 <syscall_handler>:
__attribute__((weak)) void swi_isr(void)
{
}

__attribute__((weak)) void syscall_handler(long n, long a0, long a1, long a2, long a3)
{
80003f48:	1101                	addi	sp,sp,-32
80003f4a:	ce2a                	sw	a0,28(sp)
80003f4c:	cc2e                	sw	a1,24(sp)
80003f4e:	ca32                	sw	a2,20(sp)
80003f50:	c836                	sw	a3,16(sp)
80003f52:	c63a                	sw	a4,12(sp)
    (void) n;
    (void) a0;
    (void) a1;
    (void) a2;
    (void) a3;
}
80003f54:	0001                	nop
80003f56:	6105                	addi	sp,sp,32
80003f58:	8082                	ret

Disassembly of section .text.system_init:

80003f5a <system_init>:
#endif
    __plic_set_feature(HPM_PLIC_BASE, plic_feature);
}

__attribute__((weak)) void system_init(void)
{
80003f5a:	7179                	addi	sp,sp,-48
80003f5c:	d606                	sw	ra,44(sp)

80003f5e <.LBB16>:
#ifndef CONFIG_NOT_ENALBE_ACCESS_TO_CYCLE_CSR
    uint32_t mcounteren = read_csr(CSR_MCOUNTEREN);
80003f5e:	306027f3          	csrr	a5,mcounteren
80003f62:	ce3e                	sw	a5,28(sp)
80003f64:	47f2                	lw	a5,28(sp)

80003f66 <.LBE16>:
80003f66:	cc3e                	sw	a5,24(sp)
    write_csr(CSR_MCOUNTEREN, mcounteren | 1); /* Enable MCYCLE */
80003f68:	47e2                	lw	a5,24(sp)
80003f6a:	0017e793          	ori	a5,a5,1
80003f6e:	30679073          	csrw	mcounteren,a5
80003f72:	47a1                	li	a5,8
80003f74:	c83e                	sw	a5,16(sp)

80003f76 <.LBB17>:
    return read_clear_csr(CSR_MSTATUS, mask);
80003f76:	c602                	sw	zero,12(sp)
80003f78:	47c2                	lw	a5,16(sp)
80003f7a:	3007b7f3          	csrrc	a5,mstatus,a5
80003f7e:	c63e                	sw	a5,12(sp)
80003f80:	47b2                	lw	a5,12(sp)

80003f82 <.LBE19>:
80003f82:	0001                	nop

80003f84 <.LBB20>:
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
80003f84:	28b01793          	bseti	a5,zero,0xb
80003f88:	3047b073          	csrc	mie,a5
}
80003f8c:	0001                	nop

80003f8e <.LBE20>:
    disable_irq_from_intc();
#ifdef USE_S_MODE_IRQ
    disable_s_irq_from_intc();
#endif

    enable_plic_feature();
80003f8e:	1d4030ef          	jal	80007162 <enable_plic_feature>

80003f92 <.LBB22>:
    set_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
80003f92:	28b01793          	bseti	a5,zero,0xb
80003f96:	3047a073          	csrs	mie,a5
}
80003f9a:	0001                	nop
80003f9c:	47a1                	li	a5,8
80003f9e:	ca3e                	sw	a5,20(sp)

80003fa0 <.LBB24>:
    set_csr(CSR_MSTATUS, mask);
80003fa0:	47d2                	lw	a5,20(sp)
80003fa2:	3007a073          	csrs	mstatus,a5
}
80003fa6:	0001                	nop

80003fa8 <.LBE24>:
#endif

#if defined(CONFIG_ENABLE_BPOR_RETENTION) && CONFIG_ENABLE_BPOR_RETENTION
    bpor_enable_reg_value_retention(HPM_BPOR);
#endif
}
80003fa8:	0001                	nop
80003faa:	50b2                	lw	ra,44(sp)
80003fac:	6145                	addi	sp,sp,48
80003fae:	8082                	ret

Disassembly of section .text.sysctl_resource_target_is_busy:

80003fb0 <sysctl_resource_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] resource target resource index
 * @return true if target resource is busy
 */
static inline bool sysctl_resource_target_is_busy(SYSCTL_Type *ptr, sysctl_resource_t resource)
{
80003fb0:	1141                	addi	sp,sp,-16
80003fb2:	c62a                	sw	a0,12(sp)
80003fb4:	87ae                	mv	a5,a1
80003fb6:	00f11523          	sh	a5,10(sp)
    return ptr->RESOURCE[resource] & SYSCTL_RESOURCE_LOC_BUSY_MASK;
80003fba:	00a15783          	lhu	a5,10(sp)
80003fbe:	4732                	lw	a4,12(sp)
80003fc0:	078a                	slli	a5,a5,0x2
80003fc2:	97ba                	add	a5,a5,a4
80003fc4:	4398                	lw	a4,0(a5)
80003fc6:	400007b7          	lui	a5,0x40000
80003fca:	8ff9                	and	a5,a5,a4
80003fcc:	00f037b3          	snez	a5,a5
80003fd0:	0ff7f793          	zext.b	a5,a5
}
80003fd4:	853e                	mv	a0,a5
80003fd6:	0141                	addi	sp,sp,16
80003fd8:	8082                	ret

Disassembly of section .text.sysctl_config_clock:

80003fda <sysctl_config_clock>:
    }
    return status_success;
}

hpm_stat_t sysctl_config_clock(SYSCTL_Type *ptr, clock_node_t node_index, clock_source_t source, uint32_t divide_by)
{
80003fda:	7179                	addi	sp,sp,-48
80003fdc:	d606                	sw	ra,44(sp)
80003fde:	c62a                	sw	a0,12(sp)
80003fe0:	87ae                	mv	a5,a1
80003fe2:	8732                	mv	a4,a2
80003fe4:	c236                	sw	a3,4(sp)
80003fe6:	00f105a3          	sb	a5,11(sp)
80003fea:	87ba                	mv	a5,a4
80003fec:	00f10523          	sb	a5,10(sp)
    uint32_t node = (uint32_t) node_index;
80003ff0:	00b14783          	lbu	a5,11(sp)
80003ff4:	ce3e                	sw	a5,28(sp)
    if (node >= clock_node_adc_start) {
80003ff6:	4772                	lw	a4,28(sp)
80003ff8:	04800793          	li	a5,72
80003ffc:	00e7f463          	bgeu	a5,a4,80004004 <.L103>
        return status_invalid_argument;
80004000:	4789                	li	a5,2
80004002:	a095                	j	80004066 <.L104>

80004004 <.L103>:
    }

    if (source >= clock_source_general_source_end) {
80004004:	00a14703          	lbu	a4,10(sp)
80004008:	479d                	li	a5,7
8000400a:	00e7f463          	bgeu	a5,a4,80004012 <.L105>
        return status_invalid_argument;
8000400e:	4789                	li	a5,2
80004010:	a899                	j	80004066 <.L104>

80004012 <.L105>:
    }
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
80004012:	4732                	lw	a4,12(sp)
80004014:	47f2                	lw	a5,28(sp)
80004016:	60078793          	addi	a5,a5,1536 # 40000600 <_extram_size+0x3e000600>
8000401a:	078a                	slli	a5,a5,0x2
8000401c:	97ba                	add	a5,a5,a4
8000401e:	439c                	lw	a5,0(a5)
80004020:	8007f713          	andi	a4,a5,-2048
        (SYSCTL_CLOCK_MUX_SET(source) | SYSCTL_CLOCK_DIV_SET(divide_by - 1));
80004024:	00a14783          	lbu	a5,10(sp)
80004028:	07a2                	slli	a5,a5,0x8
8000402a:	7007f693          	andi	a3,a5,1792
8000402e:	4792                	lw	a5,4(sp)
80004030:	17fd                	addi	a5,a5,-1
80004032:	0ff7f793          	zext.b	a5,a5
80004036:	8fd5                	or	a5,a5,a3
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
80004038:	8f5d                	or	a4,a4,a5
8000403a:	46b2                	lw	a3,12(sp)
8000403c:	47f2                	lw	a5,28(sp)
8000403e:	60078793          	addi	a5,a5,1536
80004042:	078a                	slli	a5,a5,0x2
80004044:	97b6                	add	a5,a5,a3
80004046:	c398                	sw	a4,0(a5)
    while (sysctl_clock_target_is_busy(ptr, node)) {
80004048:	0001                	nop

8000404a <.L106>:
8000404a:	45f2                	lw	a1,28(sp)
8000404c:	4532                	lw	a0,12(sp)
8000404e:	140030ef          	jal	8000718e <sysctl_clock_target_is_busy>
80004052:	87aa                	mv	a5,a0
80004054:	fbfd                	bnez	a5,8000404a <.L106>
    }
    if ((node == clock_node_cpu0) || (node == clock_node_cpu1)) {
80004056:	47f2                	lw	a5,28(sp)
80004058:	c789                	beqz	a5,80004062 <.L107>
8000405a:	4772                	lw	a4,28(sp)
8000405c:	4789                	li	a5,2
8000405e:	00f71363          	bne	a4,a5,80004064 <.L108>

80004062 <.L107>:
        clock_update_core_clock();
80004062:	2eb9                	jal	800043c0 <clock_update_core_clock>

80004064 <.L108>:
    }
    return status_success;
80004064:	4781                	li	a5,0

80004066 <.L104>:
}
80004066:	853e                	mv	a0,a5
80004068:	50b2                	lw	ra,44(sp)
8000406a:	6145                	addi	sp,sp,48
8000406c:	8082                	ret

Disassembly of section .text.hpm_csr_get_core_cycle:

8000406e <hpm_csr_get_core_cycle>:
 *          - in user mode if the device supports M/U mode
 *
 * @return CSR cycle value in 64-bit
 */
static inline uint64_t hpm_csr_get_core_cycle(void)
{
8000406e:	7179                	addi	sp,sp,-48

80004070 <.LBB2>:
    uint64_t result;
    uint32_t resultl_first = read_csr(CSR_CYCLE);
80004070:	c0002f73          	rdcycle	t5
80004074:	d27a                	sw	t5,36(sp)
80004076:	5f12                	lw	t5,36(sp)

80004078 <.LBE2>:
80004078:	d07a                	sw	t5,32(sp)

8000407a <.LBB3>:
    uint32_t resulth = read_csr(CSR_CYCLEH);
8000407a:	c8002f73          	rdcycleh	t5
8000407e:	ce7a                	sw	t5,28(sp)
80004080:	4f72                	lw	t5,28(sp)

80004082 <.LBE3>:
80004082:	cc7a                	sw	t5,24(sp)

80004084 <.LBB4>:
    uint32_t resultl_second = read_csr(CSR_CYCLE);
80004084:	c0002f73          	rdcycle	t5
80004088:	ca7a                	sw	t5,20(sp)
8000408a:	4f52                	lw	t5,20(sp)

8000408c <.LBE4>:
8000408c:	c87a                	sw	t5,16(sp)
    if (resultl_first < resultl_second) {
8000408e:	5f82                	lw	t6,32(sp)
80004090:	4f42                	lw	t5,16(sp)
80004092:	03eff263          	bgeu	t6,t5,800040b6 <.L2>
        result = ((uint64_t)resulth << 32) | resultl_first; /* if CYCLE didn't roll over, return the value directly */
80004096:	47e2                	lw	a5,24(sp)
80004098:	8e3e                	mv	t3,a5
8000409a:	4e81                	li	t4,0
8000409c:	000e1693          	slli	a3,t3,0x0
800040a0:	4601                	li	a2,0
800040a2:	5782                	lw	a5,32(sp)
800040a4:	883e                	mv	a6,a5
800040a6:	4881                	li	a7,0
800040a8:	010667b3          	or	a5,a2,a6
800040ac:	d43e                	sw	a5,40(sp)
800040ae:	0116e7b3          	or	a5,a3,a7
800040b2:	d63e                	sw	a5,44(sp)
800040b4:	a025                	j	800040dc <.L3>

800040b6 <.L2>:
    } else {
        resulth = read_csr(CSR_CYCLEH);
800040b6:	c80026f3          	rdcycleh	a3
800040ba:	c636                	sw	a3,12(sp)
800040bc:	46b2                	lw	a3,12(sp)

800040be <.LBE5>:
800040be:	cc36                	sw	a3,24(sp)
        result = ((uint64_t)resulth << 32) | resultl_second; /* if CYCLE rolled over, need to get the CYCLEH again */
800040c0:	46e2                	lw	a3,24(sp)
800040c2:	8336                	mv	t1,a3
800040c4:	4381                	li	t2,0
800040c6:	00031793          	slli	a5,t1,0x0
800040ca:	4701                	li	a4,0
800040cc:	46c2                	lw	a3,16(sp)
800040ce:	8536                	mv	a0,a3
800040d0:	4581                	li	a1,0
800040d2:	00a766b3          	or	a3,a4,a0
800040d6:	d436                	sw	a3,40(sp)
800040d8:	8fcd                	or	a5,a5,a1
800040da:	d63e                	sw	a5,44(sp)

800040dc <.L3>:
    }
    return result;
800040dc:	5722                	lw	a4,40(sp)
800040de:	57b2                	lw	a5,44(sp)
 }
800040e0:	853a                	mv	a0,a4
800040e2:	85be                	mv	a1,a5
800040e4:	6145                	addi	sp,sp,48
800040e6:	8082                	ret

Disassembly of section .text.get_frequency_for_source:

800040e8 <get_frequency_for_source>:
    }
    return clk_freq;
}

uint32_t get_frequency_for_source(clock_source_t source)
{
800040e8:	7179                	addi	sp,sp,-48
800040ea:	d606                	sw	ra,44(sp)
800040ec:	87aa                	mv	a5,a0
800040ee:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
800040f2:	ce02                	sw	zero,28(sp)
    switch (source) {
800040f4:	00f14783          	lbu	a5,15(sp)
800040f8:	471d                	li	a4,7
800040fa:	08f76763          	bltu	a4,a5,80004188 <.L35>
800040fe:	00279713          	slli	a4,a5,0x2
80004102:	96818793          	addi	a5,gp,-1688 # 80003200 <.L37>
80004106:	97ba                	add	a5,a5,a4
80004108:	439c                	lw	a5,0(a5)
8000410a:	8782                	jr	a5

8000410c <.L44>:
    case clock_source_osc0_clk0:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
8000410c:	016e37b7          	lui	a5,0x16e3
80004110:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80004114:	ce3e                	sw	a5,28(sp)
        break;
80004116:	a89d                	j	8000418c <.L45>

80004118 <.L43>:
    case clock_source_pll0_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk0);
80004118:	4601                	li	a2,0
8000411a:	4581                	li	a1,0
8000411c:	f40c0537          	lui	a0,0xf40c0
80004120:	546040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004124:	ce2a                	sw	a0,28(sp)
        break;
80004126:	a09d                	j	8000418c <.L45>

80004128 <.L42>:
    case clock_source_pll0_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk1);
80004128:	4605                	li	a2,1
8000412a:	4581                	li	a1,0
8000412c:	f40c0537          	lui	a0,0xf40c0
80004130:	536040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004134:	ce2a                	sw	a0,28(sp)
        break;
80004136:	a899                	j	8000418c <.L45>

80004138 <.L41>:
    case clock_source_pll1_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk0);
80004138:	4601                	li	a2,0
8000413a:	4585                	li	a1,1
8000413c:	f40c0537          	lui	a0,0xf40c0
80004140:	526040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004144:	ce2a                	sw	a0,28(sp)
        break;
80004146:	a099                	j	8000418c <.L45>

80004148 <.L40>:
    case clock_source_pll1_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk1);
80004148:	4605                	li	a2,1
8000414a:	4585                	li	a1,1
8000414c:	f40c0537          	lui	a0,0xf40c0
80004150:	516040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004154:	ce2a                	sw	a0,28(sp)
        break;
80004156:	a81d                	j	8000418c <.L45>

80004158 <.L39>:
    case clock_source_pll1_clk2:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk2);
80004158:	4609                	li	a2,2
8000415a:	4585                	li	a1,1
8000415c:	f40c0537          	lui	a0,0xf40c0
80004160:	506040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004164:	ce2a                	sw	a0,28(sp)
        break;
80004166:	a01d                	j	8000418c <.L45>

80004168 <.L38>:
    case clock_source_pll2_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk0);
80004168:	4601                	li	a2,0
8000416a:	4589                	li	a1,2
8000416c:	f40c0537          	lui	a0,0xf40c0
80004170:	4f6040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004174:	ce2a                	sw	a0,28(sp)
        break;
80004176:	a819                	j	8000418c <.L45>

80004178 <.L36>:
    case clock_source_pll2_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk1);
80004178:	4605                	li	a2,1
8000417a:	4589                	li	a1,2
8000417c:	f40c0537          	lui	a0,0xf40c0
80004180:	4e6040ef          	jal	80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004184:	ce2a                	sw	a0,28(sp)
        break;
80004186:	a019                	j	8000418c <.L45>

80004188 <.L35>:
    default:
        clk_freq = 0UL;
80004188:	ce02                	sw	zero,28(sp)
        break;
8000418a:	0001                	nop

8000418c <.L45>:
    }

    return clk_freq;
8000418c:	47f2                	lw	a5,28(sp)
}
8000418e:	853e                	mv	a0,a5
80004190:	50b2                	lw	ra,44(sp)
80004192:	6145                	addi	sp,sp,48
80004194:	8082                	ret

Disassembly of section .text.get_frequency_for_ip_in_common_group:

80004196 <get_frequency_for_ip_in_common_group>:

static uint32_t get_frequency_for_ip_in_common_group(clock_node_t node)
{
80004196:	7139                	addi	sp,sp,-64
80004198:	de06                	sw	ra,60(sp)
8000419a:	87aa                	mv	a5,a0
8000419c:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
800041a0:	d602                	sw	zero,44(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(node);
800041a2:	00f14783          	lbu	a5,15(sp)
800041a6:	d43e                	sw	a5,40(sp)

    if (node_or_instance < clock_node_end) {
800041a8:	5722                	lw	a4,40(sp)
800041aa:	04e00793          	li	a5,78
800041ae:	04e7e563          	bltu	a5,a4,800041f8 <.L48>

800041b2 <.LBB6>:
        uint32_t clk_node = (uint32_t) node_or_instance;
800041b2:	57a2                	lw	a5,40(sp)
800041b4:	d23e                	sw	a5,36(sp)

        uint32_t clk_div = 1UL + SYSCTL_CLOCK_DIV_GET(HPM_SYSCTL->CLOCK[clk_node]);
800041b6:	f4000737          	lui	a4,0xf4000
800041ba:	5792                	lw	a5,36(sp)
800041bc:	60078793          	addi	a5,a5,1536
800041c0:	078a                	slli	a5,a5,0x2
800041c2:	97ba                	add	a5,a5,a4
800041c4:	439c                	lw	a5,0(a5)
800041c6:	0ff7f793          	zext.b	a5,a5
800041ca:	0785                	addi	a5,a5,1
800041cc:	d03e                	sw	a5,32(sp)
        clock_source_t clk_mux = (clock_source_t) SYSCTL_CLOCK_MUX_GET(HPM_SYSCTL->CLOCK[clk_node]);
800041ce:	f4000737          	lui	a4,0xf4000
800041d2:	5792                	lw	a5,36(sp)
800041d4:	60078793          	addi	a5,a5,1536
800041d8:	078a                	slli	a5,a5,0x2
800041da:	97ba                	add	a5,a5,a4
800041dc:	439c                	lw	a5,0(a5)
800041de:	83a1                	srli	a5,a5,0x8
800041e0:	8b9d                	andi	a5,a5,7
800041e2:	00f10fa3          	sb	a5,31(sp)
        clk_freq = get_frequency_for_source(clk_mux) / clk_div;
800041e6:	01f14783          	lbu	a5,31(sp)
800041ea:	853e                	mv	a0,a5
800041ec:	3df5                	jal	800040e8 <get_frequency_for_source>
800041ee:	872a                	mv	a4,a0
800041f0:	5782                	lw	a5,32(sp)
800041f2:	02f757b3          	divu	a5,a4,a5
800041f6:	d63e                	sw	a5,44(sp)

800041f8 <.L48>:
    }
    return clk_freq;
800041f8:	57b2                	lw	a5,44(sp)
}
800041fa:	853e                	mv	a0,a5
800041fc:	50f2                	lw	ra,60(sp)
800041fe:	6121                	addi	sp,sp,64
80004200:	8082                	ret

Disassembly of section .text.get_frequency_for_i2s:

80004202 <get_frequency_for_i2s>:
    }
    return clk_freq;
}

static uint32_t get_frequency_for_i2s(uint32_t instance)
{
80004202:	7179                	addi	sp,sp,-48
80004204:	d606                	sw	ra,44(sp)
80004206:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80004208:	ce02                	sw	zero,28(sp)
    clock_node_t node;
    uint32_t mux_in_reg;

    if (instance < I2S_INSTANCE_NUM) {
8000420a:	4732                	lw	a4,12(sp)
8000420c:	4785                	li	a5,1
8000420e:	04e7e763          	bltu	a5,a4,8000425c <.L56>
        mux_in_reg = SYSCTL_I2SCLK_MUX_GET(HPM_SYSCTL->I2SCLK[instance]);
80004212:	f4000737          	lui	a4,0xf4000
80004216:	47b2                	lw	a5,12(sp)
80004218:	70478793          	addi	a5,a5,1796
8000421c:	078a                	slli	a5,a5,0x2
8000421e:	97ba                	add	a5,a5,a4
80004220:	439c                	lw	a5,0(a5)
80004222:	83a1                	srli	a5,a5,0x8
80004224:	8b85                	andi	a5,a5,1
80004226:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg == 0) {
80004228:	47d2                	lw	a5,20(sp)
8000422a:	eb89                	bnez	a5,8000423c <.L57>
            node = clock_node_aud0 + instance;
8000422c:	47b2                	lw	a5,12(sp)
8000422e:	0ff7f793          	zext.b	a5,a5
80004232:	03578793          	addi	a5,a5,53
80004236:	00f10da3          	sb	a5,27(sp)
8000423a:	a821                	j	80004252 <.L58>

8000423c <.L57>:
        } else if (instance == 0) {
8000423c:	47b2                	lw	a5,12(sp)
8000423e:	e791                	bnez	a5,8000424a <.L59>
            node = clock_node_aud1;
80004240:	03600793          	li	a5,54
80004244:	00f10da3          	sb	a5,27(sp)
80004248:	a029                	j	80004252 <.L58>

8000424a <.L59>:
        } else {
            node = clock_node_aud0;
8000424a:	03500793          	li	a5,53
8000424e:	00f10da3          	sb	a5,27(sp)

80004252 <.L58>:
        }
        clk_freq = get_frequency_for_ip_in_common_group(node);
80004252:	01b14783          	lbu	a5,27(sp)
80004256:	853e                	mv	a0,a5
80004258:	3f3d                	jal	80004196 <get_frequency_for_ip_in_common_group>
8000425a:	ce2a                	sw	a0,28(sp)

8000425c <.L56>:
    }

    return clk_freq;
8000425c:	47f2                	lw	a5,28(sp)
}
8000425e:	853e                	mv	a0,a5
80004260:	50b2                	lw	ra,44(sp)
80004262:	6145                	addi	sp,sp,48
80004264:	8082                	ret

Disassembly of section .text.clock_set_adc_source:

80004266 <clock_set_adc_source>:
    }
    return clk_divider;
}

hpm_stat_t clock_set_adc_source(clock_name_t clock_name, clk_src_t src)
{
80004266:	1101                	addi	sp,sp,-32
80004268:	c62a                	sw	a0,12(sp)
8000426a:	87ae                	mv	a5,a1
8000426c:	00f105a3          	sb	a5,11(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80004270:	47b2                	lw	a5,12(sp)
80004272:	83a1                	srli	a5,a5,0x8
80004274:	0ff7f793          	zext.b	a5,a5
80004278:	ce3e                	sw	a5,28(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
8000427a:	47b2                	lw	a5,12(sp)
8000427c:	0ff7f793          	zext.b	a5,a5
80004280:	cc3e                	sw	a5,24(sp)

    if ((clk_src_type != CLK_SRC_GROUP_ADC) || (node_or_instance >= ADC_INSTANCE_NUM)) {
80004282:	4772                	lw	a4,28(sp)
80004284:	4785                	li	a5,1
80004286:	00f71663          	bne	a4,a5,80004292 <.L107>
8000428a:	4762                	lw	a4,24(sp)
8000428c:	478d                	li	a5,3
8000428e:	00e7f663          	bgeu	a5,a4,8000429a <.L108>

80004292 <.L107>:
        return status_clk_invalid;
80004292:	6795                	lui	a5,0x5
80004294:	5f278793          	addi	a5,a5,1522 # 55f2 <__HEAPSIZE__+0x15f2>
80004298:	a899                	j	800042ee <.L109>

8000429a <.L108>:
    }

    if ((src < clk_adc_src_ana0) || (src > clk_adc_src_ahb0)) {
8000429a:	00b14703          	lbu	a4,11(sp)
8000429e:	47bd                	li	a5,15
800042a0:	00e7f763          	bgeu	a5,a4,800042ae <.L110>
800042a4:	00b14703          	lbu	a4,11(sp)
800042a8:	47c5                	li	a5,17
800042aa:	00e7f663          	bgeu	a5,a4,800042b6 <.L111>

800042ae <.L110>:
        return status_clk_src_invalid;
800042ae:	6795                	lui	a5,0x5
800042b0:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
800042b4:	a82d                	j	800042ee <.L109>

800042b6 <.L111>:
    }

    uint32_t clk_src_index = GET_CLK_SRC_INDEX(src);
800042b6:	00b14783          	lbu	a5,11(sp)
800042ba:	8bbd                	andi	a5,a5,15
800042bc:	ca3e                	sw	a5,20(sp)
    HPM_SYSCTL->ADCCLK[node_or_instance] =
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
800042be:	f4000737          	lui	a4,0xf4000
800042c2:	47e2                	lw	a5,24(sp)
800042c4:	70078793          	addi	a5,a5,1792
800042c8:	078a                	slli	a5,a5,0x2
800042ca:	97ba                	add	a5,a5,a4
800042cc:	439c                	lw	a5,0(a5)
800042ce:	eff7f713          	andi	a4,a5,-257
800042d2:	47d2                	lw	a5,20(sp)
800042d4:	07a2                	slli	a5,a5,0x8
800042d6:	1007f793          	andi	a5,a5,256
    HPM_SYSCTL->ADCCLK[node_or_instance] =
800042da:	f40006b7          	lui	a3,0xf4000
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
800042de:	8f5d                	or	a4,a4,a5
    HPM_SYSCTL->ADCCLK[node_or_instance] =
800042e0:	47e2                	lw	a5,24(sp)
800042e2:	70078793          	addi	a5,a5,1792
800042e6:	078a                	slli	a5,a5,0x2
800042e8:	97b6                	add	a5,a5,a3
800042ea:	c398                	sw	a4,0(a5)

    return status_success;
800042ec:	4781                	li	a5,0

800042ee <.L109>:
}
800042ee:	853e                	mv	a0,a5
800042f0:	6105                	addi	sp,sp,32
800042f2:	8082                	ret

Disassembly of section .text.clock_add_to_group:

800042f4 <clock_add_to_group>:
{
    switch_ip_clock(clock_name, CLOCK_OFF);
}

void clock_add_to_group(clock_name_t clock_name, uint32_t group)
{
800042f4:	7179                	addi	sp,sp,-48
800042f6:	d606                	sw	ra,44(sp)
800042f8:	c62a                	sw	a0,12(sp)
800042fa:	c42e                	sw	a1,8(sp)
    uint32_t resource = GET_CLK_RESOURCE_FROM_NAME(clock_name);
800042fc:	47b2                	lw	a5,12(sp)
800042fe:	83c1                	srli	a5,a5,0x10
80004300:	ce3e                	sw	a5,28(sp)

    if (resource < sysctl_resource_end) {
80004302:	4772                	lw	a4,28(sp)
80004304:	17b00793          	li	a5,379
80004308:	00e7ef63          	bltu	a5,a4,80004326 <.L155>
        sysctl_enable_group_resource(HPM_SYSCTL, group, resource, true);
8000430c:	47a2                	lw	a5,8(sp)
8000430e:	0ff7f793          	zext.b	a5,a5
80004312:	4772                	lw	a4,28(sp)
80004314:	08074733          	zext.h	a4,a4
80004318:	4685                	li	a3,1
8000431a:	863a                	mv	a2,a4
8000431c:	85be                	mv	a1,a5
8000431e:	f4000537          	lui	a0,0xf4000
80004322:	695020ef          	jal	800071b6 <sysctl_enable_group_resource>

80004326 <.L155>:
    }
}
80004326:	0001                	nop
80004328:	50b2                	lw	ra,44(sp)
8000432a:	6145                	addi	sp,sp,48
8000432c:	8082                	ret

Disassembly of section .text.clock_cpu_delay_ms:

8000432e <clock_cpu_delay_ms>:
    while (hpm_csr_get_core_cycle() < expected_ticks) {
    }
}

void clock_cpu_delay_ms(uint32_t ms)
{
8000432e:	715d                	addi	sp,sp,-80
80004330:	c686                	sw	ra,76(sp)
80004332:	c4a2                	sw	s0,72(sp)
80004334:	c2a6                	sw	s1,68(sp)
80004336:	c0ca                	sw	s2,64(sp)
80004338:	de4e                	sw	s3,60(sp)
8000433a:	dc52                	sw	s4,56(sp)
8000433c:	da56                	sw	s5,52(sp)
8000433e:	d85a                	sw	s6,48(sp)
80004340:	d65e                	sw	s7,44(sp)
80004342:	c62a                	sw	a0,12(sp)
    uint64_t expected_ticks = hpm_csr_get_core_cycle() + (uint64_t)clock_get_core_clock_ticks_per_ms() * (uint64_t)ms;
80004344:	332d                	jal	8000406e <hpm_csr_get_core_cycle>
80004346:	8b2a                	mv	s6,a0
80004348:	8bae                	mv	s7,a1
8000434a:	262030ef          	jal	800075ac <clock_get_core_clock_ticks_per_ms>
8000434e:	87aa                	mv	a5,a0
80004350:	8a3e                	mv	s4,a5
80004352:	4a81                	li	s5,0
80004354:	47b2                	lw	a5,12(sp)
80004356:	893e                	mv	s2,a5
80004358:	4981                	li	s3,0
8000435a:	032a8733          	mul	a4,s5,s2
8000435e:	034987b3          	mul	a5,s3,s4
80004362:	97ba                	add	a5,a5,a4
80004364:	032a0733          	mul	a4,s4,s2
80004368:	032a34b3          	mulhu	s1,s4,s2
8000436c:	843a                	mv	s0,a4
8000436e:	97a6                	add	a5,a5,s1
80004370:	84be                	mv	s1,a5
80004372:	008b0733          	add	a4,s6,s0
80004376:	86ba                	mv	a3,a4
80004378:	0166b6b3          	sltu	a3,a3,s6
8000437c:	009b87b3          	add	a5,s7,s1
80004380:	96be                	add	a3,a3,a5
80004382:	87b6                	mv	a5,a3
80004384:	cc3a                	sw	a4,24(sp)
80004386:	ce3e                	sw	a5,28(sp)
    while (hpm_csr_get_core_cycle() < expected_ticks) {
80004388:	0001                	nop

8000438a <.L179>:
8000438a:	31d5                	jal	8000406e <hpm_csr_get_core_cycle>
8000438c:	872a                	mv	a4,a0
8000438e:	87ae                	mv	a5,a1
80004390:	46f2                	lw	a3,28(sp)
80004392:	863e                	mv	a2,a5
80004394:	fed66be3          	bltu	a2,a3,8000438a <.L179>
80004398:	46f2                	lw	a3,28(sp)
8000439a:	863e                	mv	a2,a5
8000439c:	00c69663          	bne	a3,a2,800043a8 <.L181>
800043a0:	46e2                	lw	a3,24(sp)
800043a2:	87ba                	mv	a5,a4
800043a4:	fed7e3e3          	bltu	a5,a3,8000438a <.L179>

800043a8 <.L181>:
    }
}
800043a8:	0001                	nop
800043aa:	40b6                	lw	ra,76(sp)
800043ac:	4426                	lw	s0,72(sp)
800043ae:	4496                	lw	s1,68(sp)
800043b0:	4906                	lw	s2,64(sp)
800043b2:	59f2                	lw	s3,60(sp)
800043b4:	5a62                	lw	s4,56(sp)
800043b6:	5ad2                	lw	s5,52(sp)
800043b8:	5b42                	lw	s6,48(sp)
800043ba:	5bb2                	lw	s7,44(sp)
800043bc:	6161                	addi	sp,sp,80
800043be:	8082                	ret

Disassembly of section .text.clock_update_core_clock:

800043c0 <clock_update_core_clock>:

void clock_update_core_clock(void)
{
800043c0:	1101                	addi	sp,sp,-32
800043c2:	ce06                	sw	ra,28(sp)

800043c4 <.LBB14>:
    uint32_t hart_id = read_csr(CSR_MHARTID);
800043c4:	f14027f3          	csrr	a5,mhartid
800043c8:	c63e                	sw	a5,12(sp)
800043ca:	47b2                	lw	a5,12(sp)

800043cc <.LBE14>:
800043cc:	c43e                	sw	a5,8(sp)
    clock_name_t cpu_clk_name = (hart_id == 1U) ? clock_cpu1 : clock_cpu0;
800043ce:	4722                	lw	a4,8(sp)
800043d0:	4785                	li	a5,1
800043d2:	00f71663          	bne	a4,a5,800043de <.L183>
800043d6:	000807b7          	lui	a5,0x80
800043da:	0789                	addi	a5,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
800043dc:	a011                	j	800043e0 <.L184>

800043de <.L183>:
800043de:	4781                	li	a5,0

800043e0 <.L184>:
800043e0:	c23e                	sw	a5,4(sp)
    hpm_core_clock = clock_get_frequency(cpu_clk_name);
800043e2:	4512                	lw	a0,4(sp)
800043e4:	6fb020ef          	jal	800072de <clock_get_frequency>
800043e8:	872a                	mv	a4,a0
800043ea:	012007b7          	lui	a5,0x1200
800043ee:	02e7a023          	sw	a4,32(a5) # 1200020 <hpm_core_clock>
}
800043f2:	0001                	nop
800043f4:	40f2                	lw	ra,28(sp)
800043f6:	6105                	addi	sp,sp,32
800043f8:	8082                	ret

Disassembly of section .text.l1c_dc_enable:

800043fa <l1c_dc_enable>:
    }
#endif
}

void l1c_dc_enable(void)
{
800043fa:	1101                	addi	sp,sp,-32
800043fc:	ce06                	sw	ra,28(sp)

800043fe <.LBB48>:
#endif

/* get cache control register value */
ATTR_ALWAYS_INLINE static inline uint32_t l1c_get_control(void)
{
    return read_csr(CSR_MCACHE_CTL);
800043fe:	7ca027f3          	csrr	a5,0x7ca
80004402:	c63e                	sw	a5,12(sp)
80004404:	47b2                	lw	a5,12(sp)

80004406 <.LBE52>:
80004406:	0001                	nop

80004408 <.LBE50>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_dc_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
80004408:	8b89                	andi	a5,a5,2
8000440a:	00f037b3          	snez	a5,a5
8000440e:	0ff7f793          	zext.b	a5,a5

80004412 <.LBE48>:
    if (!l1c_dc_is_enabled()) {
80004412:	0017c793          	xori	a5,a5,1
80004416:	0ff7f793          	zext.b	a5,a5
8000441a:	c791                	beqz	a5,80004426 <.L11>
#ifdef L1C_DC_DISABLE_WRITEAROUND_ON_ENABLE
        l1c_dc_disable_writearound();
#else
        l1c_dc_enable_writearound();
8000441c:	2081                	jal	8000445c <l1c_dc_enable_writearound>
#endif
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DPREF_EN_MASK | HPM_MCACHE_CTL_DC_EN_MASK);
8000441e:	40200793          	li	a5,1026
80004422:	7ca7a073          	csrs	0x7ca,a5

80004426 <.L11>:
    }
}
80004426:	0001                	nop
80004428:	40f2                	lw	ra,28(sp)
8000442a:	6105                	addi	sp,sp,32
8000442c:	8082                	ret

Disassembly of section .text.l1c_ic_enable:

8000442e <l1c_ic_enable>:
        clear_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_EN_MASK);
    }
}

void l1c_ic_enable(void)
{
8000442e:	1141                	addi	sp,sp,-16

80004430 <.LBB58>:
    return read_csr(CSR_MCACHE_CTL);
80004430:	7ca027f3          	csrr	a5,0x7ca
80004434:	c63e                	sw	a5,12(sp)
80004436:	47b2                	lw	a5,12(sp)

80004438 <.LBE62>:
80004438:	0001                	nop

8000443a <.LBE60>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_ic_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_IC_EN_MASK;
8000443a:	8b85                	andi	a5,a5,1
8000443c:	00f037b3          	snez	a5,a5
80004440:	0ff7f793          	zext.b	a5,a5

80004444 <.LBE58>:
    if (!l1c_ic_is_enabled()) {
80004444:	0017c793          	xori	a5,a5,1
80004448:	0ff7f793          	zext.b	a5,a5
8000444c:	c789                	beqz	a5,80004456 <.L21>
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_IPREF_EN_MASK
8000444e:	30100793          	li	a5,769
80004452:	7ca7a073          	csrs	0x7ca,a5

80004456 <.L21>:
                              | HPM_MCACHE_CTL_CCTL_SUEN_MASK
                              | HPM_MCACHE_CTL_IC_EN_MASK);
    }
}
80004456:	0001                	nop
80004458:	0141                	addi	sp,sp,16
8000445a:	8082                	ret

Disassembly of section .text.l1c_dc_enable_writearound:

8000445c <l1c_dc_enable_writearound>:
    l1c_op(HPM_L1C_CCTL_CMD_L1I_VA_UNLOCK, address, size);
}

void l1c_dc_enable_writearound(void)
{
    set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_WAROUND_MASK);
8000445c:	6799                	lui	a5,0x6
8000445e:	7ca7a073          	csrs	0x7ca,a5
}
80004462:	0001                	nop
80004464:	8082                	ret

Disassembly of section .text.sysctl_clock_set_preset:

80004466 <sysctl_clock_set_preset>:
 *
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] preset preset
 */
static inline void sysctl_clock_set_preset(SYSCTL_Type *ptr, sysctl_preset_t preset)
{
80004466:	1141                	addi	sp,sp,-16
80004468:	c62a                	sw	a0,12(sp)
8000446a:	87ae                	mv	a5,a1
8000446c:	00f105a3          	sb	a5,11(sp)
    ptr->GLOBAL00 = (ptr->GLOBAL00 & ~SYSCTL_GLOBAL00_MUX_MASK) | SYSCTL_GLOBAL00_MUX_SET(preset);
80004470:	4732                	lw	a4,12(sp)
80004472:	6789                	lui	a5,0x2
80004474:	97ba                	add	a5,a5,a4
80004476:	439c                	lw	a5,0(a5)
80004478:	f007f713          	andi	a4,a5,-256
8000447c:	00b14783          	lbu	a5,11(sp)
80004480:	8f5d                	or	a4,a4,a5
80004482:	46b2                	lw	a3,12(sp)
80004484:	6789                	lui	a5,0x2
80004486:	97b6                	add	a5,a5,a3
80004488:	c398                	sw	a4,0(a5)
}
8000448a:	0001                	nop
8000448c:	0141                	addi	sp,sp,16
8000448e:	8082                	ret

Disassembly of section .text.pllctlv2_xtal_set_rampup_time:

80004490 <pllctlv2_xtal_set_rampup_time>:
 * @param [in] ptr Base address of the PLLCTLV2 peripheral
 * @param [in] rc24m_cycles Number of RC24M clock cycles for the ramp-up period
 * @note The ramp-up time affects how quickly the crystal oscillator reaches stable operation
 */
static inline void pllctlv2_xtal_set_rampup_time(PLLCTLV2_Type *ptr, uint32_t rc24m_cycles)
{
80004490:	1141                	addi	sp,sp,-16
80004492:	c62a                	sw	a0,12(sp)
80004494:	c42e                	sw	a1,8(sp)
    ptr->XTAL = (ptr->XTAL & ~PLLCTLV2_XTAL_RAMP_TIME_MASK) | PLLCTLV2_XTAL_RAMP_TIME_SET(rc24m_cycles);
80004496:	47b2                	lw	a5,12(sp)
80004498:	4398                	lw	a4,0(a5)
8000449a:	fff007b7          	lui	a5,0xfff00
8000449e:	8f7d                	and	a4,a4,a5
800044a0:	46a2                	lw	a3,8(sp)
800044a2:	001007b7          	lui	a5,0x100
800044a6:	17fd                	addi	a5,a5,-1 # fffff <__AXI_SRAM_segment_size__+0x7ffff>
800044a8:	8ff5                	and	a5,a5,a3
800044aa:	8f5d                	or	a4,a4,a5
800044ac:	47b2                	lw	a5,12(sp)
800044ae:	c398                	sw	a4,0(a5)
}
800044b0:	0001                	nop
800044b2:	0141                	addi	sp,sp,16
800044b4:	8082                	ret

Disassembly of section .text.board_print_banner:

800044b6 <board_print_banner>:
    init_uart_pins(ptr);
    board_init_uart_clock(ptr);
}

void board_print_banner(void)
{
800044b6:	d8010113          	addi	sp,sp,-640
800044ba:	26112e23          	sw	ra,636(sp)
    const uint8_t banner[] = { "\n\
800044be:	d6018713          	addi	a4,gp,-672 # 800035f8 <.LC14>
800044c2:	878a                	mv	a5,sp
800044c4:	86ba                	mv	a3,a4
800044c6:	26f00713          	li	a4,623
800044ca:	863a                	mv	a2,a4
800044cc:	85b6                	mv	a1,a3
800044ce:	853e                	mv	a0,a5
800044d0:	376010ef          	jal	80005846 <memcpy>
\\__|  \\__|\\__|      \\__|     \\__|\\__| \\_______|\\__|       \\______/\n\
----------------------------------------------------------------------\n" };
#ifdef SDK_VERSION_STRING
    printf("hpm_sdk: %s\n", SDK_VERSION_STRING);
#endif
    printf("%s", banner);
800044d4:	878a                	mv	a5,sp
800044d6:	85be                	mv	a1,a5
800044d8:	d5c18513          	addi	a0,gp,-676 # 800035f4 <.LC15>
800044dc:	67a010ef          	jal	80005b56 <printf>
}
800044e0:	0001                	nop
800044e2:	27c12083          	lw	ra,636(sp)
800044e6:	28010113          	addi	sp,sp,640
800044ea:	8082                	ret

Disassembly of section .text.board_init_clock:

800044ec <board_init_clock>:

    pmp_config(&pmp_entry[0], index);
}

void board_init_clock(void)
{
800044ec:	1101                	addi	sp,sp,-32
800044ee:	ce06                	sw	ra,28(sp)
    uint32_t cpu0_freq = clock_get_frequency(clock_cpu0);
800044f0:	4501                	li	a0,0
800044f2:	5ed020ef          	jal	800072de <clock_get_frequency>
800044f6:	c62a                	sw	a0,12(sp)
    if (cpu0_freq == PLLCTL_SOC_PLL_REFCLK_FREQ) {
800044f8:	4732                	lw	a4,12(sp)
800044fa:	016e37b7          	lui	a5,0x16e3
800044fe:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80004502:	00f71d63          	bne	a4,a5,8000451c <.L134>
        /* Configure the External OSC ramp-up time: ~9ms */
        pllctlv2_xtal_set_rampup_time(HPM_PLLCTLV2, 32ul * 1000ul * 9u);
80004506:	000467b7          	lui	a5,0x46
8000450a:	50078593          	addi	a1,a5,1280 # 46500 <__DLM_segment_size__+0x6500>
8000450e:	f40c0537          	lui	a0,0xf40c0
80004512:	3fbd                	jal	80004490 <pllctlv2_xtal_set_rampup_time>

        /* select clock setting preset1 */
        sysctl_clock_set_preset(HPM_SYSCTL, 2);
80004514:	4589                	li	a1,2
80004516:	f4000537          	lui	a0,0xf4000
8000451a:	37b1                	jal	80004466 <sysctl_clock_set_preset>

8000451c <.L134>:
    }
    /* Add Clocks to group 0 */
    clock_add_to_group(clock_cpu0, 0);
8000451c:	4581                	li	a1,0
8000451e:	4501                	li	a0,0
80004520:	3bd1                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_mchtmr0, 0);
80004522:	4581                	li	a1,0
80004524:	010607b7          	lui	a5,0x1060
80004528:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
8000452c:	33e1                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_ahb0, 0);
8000452e:	4581                	li	a1,0
80004530:	010007b7          	lui	a5,0x1000
80004534:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80004538:	3b75                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_axif, 0);
8000453a:	4581                	li	a1,0
8000453c:	77c1                	lui	a5,0xffff0
8000453e:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80004542:	3b4d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_axis, 0);
80004544:	4581                	li	a1,0
80004546:	010107b7          	lui	a5,0x1010
8000454a:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
8000454e:	335d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_axic, 0);
80004550:	4581                	li	a1,0
80004552:	010207b7          	lui	a5,0x1020
80004556:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
8000455a:	3b69                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_axin, 0);
8000455c:	4581                	li	a1,0
8000455e:	010307b7          	lui	a5,0x1030
80004562:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
80004566:	3379                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_rom0, 0);
80004568:	4581                	li	a1,0
8000456a:	010407b7          	lui	a5,0x1040
8000456e:	60678513          	addi	a0,a5,1542 # 1040606 <_flash_size+0x40606>
80004572:	3349                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_xpi0, 0);
80004574:	4581                	li	a1,0
80004576:	016f07b7          	lui	a5,0x16f0
8000457a:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
8000457e:	3b9d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_lmm0, 0);
80004580:	4581                	li	a1,0
80004582:	010517b7          	lui	a5,0x1051
80004586:	b0078513          	addi	a0,a5,-1280 # 1050b00 <_flash_size+0x50b00>
8000458a:	33ad                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_lmm1, 0);
8000458c:	4581                	li	a1,0
8000458e:	010517b7          	lui	a5,0x1051
80004592:	c0078513          	addi	a0,a5,-1024 # 1050c00 <_flash_size+0x50c00>
80004596:	3bb9                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_ram0, 0);
80004598:	4581                	li	a1,0
8000459a:	017107b7          	lui	a5,0x1710
8000459e:	50078513          	addi	a0,a5,1280 # 1710500 <__SHARE_RAM_segment_end__+0x410500>
800045a2:	3b89                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_ram1, 0);
800045a4:	4581                	li	a1,0
800045a6:	017207b7          	lui	a5,0x1720
800045aa:	50178513          	addi	a0,a5,1281 # 1720501 <__SHARE_RAM_segment_end__+0x420501>
800045ae:	3399                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_hdma, 0);
800045b0:	4581                	li	a1,0
800045b2:	013b07b7          	lui	a5,0x13b0
800045b6:	40078513          	addi	a0,a5,1024 # 13b0400 <__SHARE_RAM_segment_end__+0xb0400>
800045ba:	3b2d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_xdma, 0);
800045bc:	4581                	li	a1,0
800045be:	017307b7          	lui	a5,0x1730
800045c2:	60478513          	addi	a0,a5,1540 # 1730604 <__SHARE_RAM_segment_end__+0x430604>
800045c6:	333d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_gpio, 0);
800045c8:	4581                	li	a1,0
800045ca:	013907b7          	lui	a5,0x1390
800045ce:	40078513          	addi	a0,a5,1024 # 1390400 <__SHARE_RAM_segment_end__+0x90400>
800045d2:	330d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_ptpc, 0);
800045d4:	4581                	li	a1,0
800045d6:	015107b7          	lui	a5,0x1510
800045da:	40078513          	addi	a0,a5,1024 # 1510400 <__SHARE_RAM_segment_end__+0x210400>
800045de:	3b19                	jal	800042f4 <clock_add_to_group>
    /* Motor Related */
    clock_add_to_group(clock_qei0, 0);
800045e0:	4581                	li	a1,0
800045e2:	015207b7          	lui	a5,0x1520
800045e6:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
800045ea:	3329                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qei1, 0);
800045ec:	4581                	li	a1,0
800045ee:	015307b7          	lui	a5,0x1530
800045f2:	40078513          	addi	a0,a5,1024 # 1530400 <__SHARE_RAM_segment_end__+0x230400>
800045f6:	39fd                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qei2, 0);
800045f8:	4581                	li	a1,0
800045fa:	015407b7          	lui	a5,0x1540
800045fe:	40078513          	addi	a0,a5,1024 # 1540400 <__SHARE_RAM_segment_end__+0x240400>
80004602:	39cd                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qei3, 0);
80004604:	4581                	li	a1,0
80004606:	015507b7          	lui	a5,0x1550
8000460a:	40078513          	addi	a0,a5,1024 # 1550400 <__SHARE_RAM_segment_end__+0x250400>
8000460e:	31dd                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qeo0, 0);
80004610:	4581                	li	a1,0
80004612:	015607b7          	lui	a5,0x1560
80004616:	40078513          	addi	a0,a5,1024 # 1560400 <__SHARE_RAM_segment_end__+0x260400>
8000461a:	39e9                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qeo1, 0);
8000461c:	4581                	li	a1,0
8000461e:	015707b7          	lui	a5,0x1570
80004622:	40078513          	addi	a0,a5,1024 # 1570400 <__SHARE_RAM_segment_end__+0x270400>
80004626:	31f9                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qeo2, 0);
80004628:	4581                	li	a1,0
8000462a:	015807b7          	lui	a5,0x1580
8000462e:	40078513          	addi	a0,a5,1024 # 1580400 <__SHARE_RAM_segment_end__+0x280400>
80004632:	31c9                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_qeo3, 0);
80004634:	4581                	li	a1,0
80004636:	015907b7          	lui	a5,0x1590
8000463a:	40078513          	addi	a0,a5,1024 # 1590400 <__SHARE_RAM_segment_end__+0x290400>
8000463e:	395d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_pwm0, 0);
80004640:	4581                	li	a1,0
80004642:	015a07b7          	lui	a5,0x15a0
80004646:	40078513          	addi	a0,a5,1024 # 15a0400 <__SHARE_RAM_segment_end__+0x2a0400>
8000464a:	316d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_pwm1, 0);
8000464c:	4581                	li	a1,0
8000464e:	015b07b7          	lui	a5,0x15b0
80004652:	40078513          	addi	a0,a5,1024 # 15b0400 <__SHARE_RAM_segment_end__+0x2b0400>
80004656:	3979                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_pwm2, 0);
80004658:	4581                	li	a1,0
8000465a:	015c07b7          	lui	a5,0x15c0
8000465e:	40078513          	addi	a0,a5,1024 # 15c0400 <__SHARE_RAM_segment_end__+0x2c0400>
80004662:	3949                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_pwm3, 0);
80004664:	4581                	li	a1,0
80004666:	015d07b7          	lui	a5,0x15d0
8000466a:	40078513          	addi	a0,a5,1024 # 15d0400 <__SHARE_RAM_segment_end__+0x2d0400>
8000466e:	3159                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_rdc0, 0);
80004670:	4581                	li	a1,0
80004672:	015e07b7          	lui	a5,0x15e0
80004676:	40078513          	addi	a0,a5,1024 # 15e0400 <__SHARE_RAM_segment_end__+0x2e0400>
8000467a:	39ad                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_rdc1, 0);
8000467c:	4581                	li	a1,0
8000467e:	015f07b7          	lui	a5,0x15f0
80004682:	40078513          	addi	a0,a5,1024 # 15f0400 <__SHARE_RAM_segment_end__+0x2f0400>
80004686:	31bd                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_plb0, 0);
80004688:	4581                	li	a1,0
8000468a:	016207b7          	lui	a5,0x1620
8000468e:	40078513          	addi	a0,a5,1024 # 1620400 <__SHARE_RAM_segment_end__+0x320400>
80004692:	318d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_sei0, 0);
80004694:	4581                	li	a1,0
80004696:	016307b7          	lui	a5,0x1630
8000469a:	40078513          	addi	a0,a5,1024 # 1630400 <__SHARE_RAM_segment_end__+0x330400>
8000469e:	3999                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_mtg0, 0);
800046a0:	4581                	li	a1,0
800046a2:	016407b7          	lui	a5,0x1640
800046a6:	40078513          	addi	a0,a5,1024 # 1640400 <__SHARE_RAM_segment_end__+0x340400>
800046aa:	31a9                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_mtg1, 0);
800046ac:	4581                	li	a1,0
800046ae:	016507b7          	lui	a5,0x1650
800046b2:	40078513          	addi	a0,a5,1024 # 1650400 <__SHARE_RAM_segment_end__+0x350400>
800046b6:	393d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_vsc0, 0);
800046b8:	4581                	li	a1,0
800046ba:	016607b7          	lui	a5,0x1660
800046be:	40078513          	addi	a0,a5,1024 # 1660400 <__SHARE_RAM_segment_end__+0x360400>
800046c2:	390d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_vsc1, 0);
800046c4:	4581                	li	a1,0
800046c6:	016707b7          	lui	a5,0x1670
800046ca:	40078513          	addi	a0,a5,1024 # 1670400 <__SHARE_RAM_segment_end__+0x370400>
800046ce:	311d                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_clc0, 0);
800046d0:	4581                	li	a1,0
800046d2:	016807b7          	lui	a5,0x1680
800046d6:	40078513          	addi	a0,a5,1024 # 1680400 <__SHARE_RAM_segment_end__+0x380400>
800046da:	3929                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_clc1, 0);
800046dc:	4581                	li	a1,0
800046de:	016907b7          	lui	a5,0x1690
800046e2:	40078513          	addi	a0,a5,1024 # 1690400 <__SHARE_RAM_segment_end__+0x390400>
800046e6:	3139                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_emds, 0);
800046e8:	4581                	li	a1,0
800046ea:	016a07b7          	lui	a5,0x16a0
800046ee:	40078513          	addi	a0,a5,1024 # 16a0400 <__SHARE_RAM_segment_end__+0x3a0400>
800046f2:	3109                	jal	800042f4 <clock_add_to_group>
    /* Connect Group0 to CPU0 */
    clock_connect_group_to_cpu(0, 0);
800046f4:	4581                	li	a1,0
800046f6:	4501                	li	a0,0
800046f8:	689020ef          	jal	80007580 <clock_connect_group_to_cpu>

    /* Add the CPU1 clock to Group1 */
    clock_add_to_group(clock_cpu1, 1);
800046fc:	4585                	li	a1,1
800046fe:	000807b7          	lui	a5,0x80
80004702:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004706:	36fd                	jal	800042f4 <clock_add_to_group>
    clock_add_to_group(clock_mchtmr1, 1);
80004708:	4585                	li	a1,1
8000470a:	010807b7          	lui	a5,0x1080
8000470e:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004712:	36cd                	jal	800042f4 <clock_add_to_group>
    /* Connect Group1 to CPU1 */
    clock_connect_group_to_cpu(1, 1);
80004714:	4585                	li	a1,1
80004716:	4505                	li	a0,1
80004718:	669020ef          	jal	80007580 <clock_connect_group_to_cpu>

    /* Bump up DCDC voltage to 1275mv */
    pcfg_dcdc_set_voltage(HPM_PCFG, 1275);
8000471c:	4fb00593          	li	a1,1275
80004720:	f4104537          	lui	a0,0xf4104
80004724:	62a040ef          	jal	80008d4e <pcfg_dcdc_set_voltage>
    pcfg_dcdc_switch_to_dcm_mode(HPM_PCFG);
80004728:	f4104537          	lui	a0,0xf4104
8000472c:	1c9000ef          	jal	800050f4 <pcfg_dcdc_switch_to_dcm_mode>

    /* Set CPU clock to 600MHz */
    clock_set_source_divider(clock_cpu0, clk_src_pll0_clk0, 1);
80004730:	4605                	li	a2,1
80004732:	4585                	li	a1,1
80004734:	4501                	li	a0,0
80004736:	567020ef          	jal	8000749c <clock_set_source_divider>
    clock_set_source_divider(clock_cpu1, clk_src_pll0_clk0, 1);
8000473a:	4605                	li	a2,1
8000473c:	4585                	li	a1,1
8000473e:	000807b7          	lui	a5,0x80
80004742:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004746:	557020ef          	jal	8000749c <clock_set_source_divider>

    /* Configure mchtmr to 24MHz */
    clock_set_source_divider(clock_mchtmr0, clk_src_osc24m, 1);
8000474a:	4605                	li	a2,1
8000474c:	4581                	li	a1,0
8000474e:	010607b7          	lui	a5,0x1060
80004752:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004756:	547020ef          	jal	8000749c <clock_set_source_divider>
    clock_set_source_divider(clock_mchtmr1, clk_src_osc24m, 1);
8000475a:	4605                	li	a2,1
8000475c:	4581                	li	a1,0
8000475e:	010807b7          	lui	a5,0x1080
80004762:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004766:	537020ef          	jal	8000749c <clock_set_source_divider>

    clock_update_core_clock();
8000476a:	3999                	jal	800043c0 <clock_update_core_clock>
}
8000476c:	0001                	nop
8000476e:	40f2                	lw	ra,28(sp)
80004770:	6105                	addi	sp,sp,32
80004772:	8082                	ret

Disassembly of section .text.board_init_adc_clock:

80004774 <board_init_adc_clock>:
{
    init_adc16_pins();
}

uint32_t board_init_adc_clock(void *ptr, bool clk_src_bus)  /* motor system should be use clk_adc_src_ahb0 */
{
80004774:	7179                	addi	sp,sp,-48
80004776:	d606                	sw	ra,44(sp)
80004778:	c62a                	sw	a0,12(sp)
8000477a:	87ae                	mv	a5,a1
8000477c:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80004780:	ce02                	sw	zero,28(sp)

    if (ptr == (void *)HPM_ADC0) {
80004782:	4732                	lw	a4,12(sp)
80004784:	f01007b7          	lui	a5,0xf0100
80004788:	04f71763          	bne	a4,a5,800047d6 <.L159>
        clock_add_to_group(clock_adc0, 0);
8000478c:	4581                	li	a1,0
8000478e:	013d07b7          	lui	a5,0x13d0
80004792:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004796:	3eb9                	jal	800042f4 <clock_add_to_group>
        if (clk_src_bus) {
80004798:	00b14783          	lbu	a5,11(sp)
8000479c:	cb81                	beqz	a5,800047ac <.L160>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ahb0);
8000479e:	45c5                	li	a1,17
800047a0:	013d07b7          	lui	a5,0x13d0
800047a4:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
800047a8:	3c7d                	jal	80004266 <clock_set_adc_source>
800047aa:	a831                	j	800047c6 <.L161>

800047ac <.L160>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ana0);
800047ac:	45c1                	li	a1,16
800047ae:	013d07b7          	lui	a5,0x13d0
800047b2:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
800047b6:	3c45                	jal	80004266 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
800047b8:	4611                	li	a2,4
800047ba:	458d                	li	a1,3
800047bc:	77c1                	lui	a5,0xffff0
800047be:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
800047c2:	4db020ef          	jal	8000749c <clock_set_source_divider>

800047c6 <.L161>:
        }
        freq = clock_get_frequency(clock_adc0);
800047c6:	013d07b7          	lui	a5,0x13d0
800047ca:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
800047ce:	311020ef          	jal	800072de <clock_get_frequency>
800047d2:	ce2a                	sw	a0,28(sp)
800047d4:	a8f5                	j	800048d0 <.L162>

800047d6 <.L159>:
    } else if (ptr == (void *)HPM_ADC1) {
800047d6:	4732                	lw	a4,12(sp)
800047d8:	f01047b7          	lui	a5,0xf0104
800047dc:	04f71763          	bne	a4,a5,8000482a <.L163>
        clock_add_to_group(clock_adc1, 0);
800047e0:	4581                	li	a1,0
800047e2:	013e07b7          	lui	a5,0x13e0
800047e6:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
800047ea:	3629                	jal	800042f4 <clock_add_to_group>
        if (clk_src_bus) {
800047ec:	00b14783          	lbu	a5,11(sp)
800047f0:	cb81                	beqz	a5,80004800 <.L164>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ahb0);
800047f2:	45c5                	li	a1,17
800047f4:	013e07b7          	lui	a5,0x13e0
800047f8:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
800047fc:	34ad                	jal	80004266 <clock_set_adc_source>
800047fe:	a831                	j	8000481a <.L165>

80004800 <.L164>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ana1);
80004800:	45c1                	li	a1,16
80004802:	013e07b7          	lui	a5,0x13e0
80004806:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
8000480a:	3cb1                	jal	80004266 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
8000480c:	4611                	li	a2,4
8000480e:	458d                	li	a1,3
80004810:	77c1                	lui	a5,0xffff0
80004812:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004816:	487020ef          	jal	8000749c <clock_set_source_divider>

8000481a <.L165>:
        }
        freq = clock_get_frequency(clock_adc1);
8000481a:	013e07b7          	lui	a5,0x13e0
8000481e:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004822:	2bd020ef          	jal	800072de <clock_get_frequency>
80004826:	ce2a                	sw	a0,28(sp)
80004828:	a065                	j	800048d0 <.L162>

8000482a <.L163>:
    } else if (ptr == (void *)HPM_ADC2) {
8000482a:	4732                	lw	a4,12(sp)
8000482c:	f01087b7          	lui	a5,0xf0108
80004830:	04f71763          	bne	a4,a5,8000487e <.L166>
        clock_add_to_group(clock_adc2, 0);
80004834:	4581                	li	a1,0
80004836:	013f07b7          	lui	a5,0x13f0
8000483a:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
8000483e:	3c5d                	jal	800042f4 <clock_add_to_group>
        if (clk_src_bus) {
80004840:	00b14783          	lbu	a5,11(sp)
80004844:	cb81                	beqz	a5,80004854 <.L167>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ahb0);
80004846:	45c5                	li	a1,17
80004848:	013f07b7          	lui	a5,0x13f0
8000484c:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004850:	3c19                	jal	80004266 <clock_set_adc_source>
80004852:	a831                	j	8000486e <.L168>

80004854 <.L167>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ana2);
80004854:	45c1                	li	a1,16
80004856:	013f07b7          	lui	a5,0x13f0
8000485a:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
8000485e:	3421                	jal	80004266 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004860:	4611                	li	a2,4
80004862:	458d                	li	a1,3
80004864:	77c1                	lui	a5,0xffff0
80004866:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
8000486a:	433020ef          	jal	8000749c <clock_set_source_divider>

8000486e <.L168>:
        }
        freq = clock_get_frequency(clock_adc2);
8000486e:	013f07b7          	lui	a5,0x13f0
80004872:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004876:	269020ef          	jal	800072de <clock_get_frequency>
8000487a:	ce2a                	sw	a0,28(sp)
8000487c:	a891                	j	800048d0 <.L162>

8000487e <.L166>:
    } else if (ptr == (void *)HPM_ADC3) {
8000487e:	4732                	lw	a4,12(sp)
80004880:	f010c7b7          	lui	a5,0xf010c
80004884:	04f71663          	bne	a4,a5,800048d0 <.L162>
        clock_add_to_group(clock_adc3, 0);
80004888:	4581                	li	a1,0
8000488a:	014007b7          	lui	a5,0x1400
8000488e:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004892:	348d                	jal	800042f4 <clock_add_to_group>
        if (clk_src_bus) {
80004894:	00b14783          	lbu	a5,11(sp)
80004898:	cb81                	beqz	a5,800048a8 <.L169>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ahb0);
8000489a:	45c5                	li	a1,17
8000489c:	014007b7          	lui	a5,0x1400
800048a0:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
800048a4:	32c9                	jal	80004266 <clock_set_adc_source>
800048a6:	a831                	j	800048c2 <.L170>

800048a8 <.L169>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ana3);
800048a8:	45c1                	li	a1,16
800048aa:	014007b7          	lui	a5,0x1400
800048ae:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
800048b2:	3a55                	jal	80004266 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
800048b4:	4611                	li	a2,4
800048b6:	458d                	li	a1,3
800048b8:	77c1                	lui	a5,0xffff0
800048ba:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
800048be:	3df020ef          	jal	8000749c <clock_set_source_divider>

800048c2 <.L170>:
        }
        freq = clock_get_frequency(clock_adc3);
800048c2:	014007b7          	lui	a5,0x1400
800048c6:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
800048ca:	215020ef          	jal	800072de <clock_get_frequency>
800048ce:	ce2a                	sw	a0,28(sp)

800048d0 <.L162>:
    } else {
        ;
    }

    return freq;
800048d0:	47f2                	lw	a5,28(sp)
}
800048d2:	853e                	mv	a0,a5
800048d4:	50b2                	lw	ra,44(sp)
800048d6:	6145                	addi	sp,sp,48
800048d8:	8082                	ret

Disassembly of section .text.uart_init:

800048da <uart_init>:
    }
    return false;
}

hpm_stat_t uart_init(UART_Type *ptr, uart_config_t *config)
{
800048da:	7179                	addi	sp,sp,-48
800048dc:	d606                	sw	ra,44(sp)
800048de:	c62a                	sw	a0,12(sp)
800048e0:	c42e                	sw	a1,8(sp)
    uint32_t tmp;
    uint8_t osc;
    uint16_t div;

    /* disable all interrupts */
    ptr->IER = 0;
800048e2:	47b2                	lw	a5,12(sp)
800048e4:	0207a223          	sw	zero,36(a5)
    /* Set DLAB to 1 */
    ptr->LCR |= UART_LCR_DLAB_MASK;
800048e8:	47b2                	lw	a5,12(sp)
800048ea:	57dc                	lw	a5,44(a5)
800048ec:	0807e713          	ori	a4,a5,128
800048f0:	47b2                	lw	a5,12(sp)
800048f2:	d7d8                	sw	a4,44(a5)

    if (!uart_calculate_baudrate(config->src_freq_in_hz, config->baudrate, &div, &osc)) {
800048f4:	47a2                	lw	a5,8(sp)
800048f6:	4398                	lw	a4,0(a5)
800048f8:	47a2                	lw	a5,8(sp)
800048fa:	43dc                	lw	a5,4(a5)
800048fc:	01b10693          	addi	a3,sp,27
80004900:	0830                	addi	a2,sp,24
80004902:	85be                	mv	a1,a5
80004904:	853a                	mv	a0,a4
80004906:	3f0030ef          	jal	80007cf6 <uart_calculate_baudrate>
8000490a:	87aa                	mv	a5,a0
8000490c:	0017c793          	xori	a5,a5,1
80004910:	0ff7f793          	zext.b	a5,a5
80004914:	c781                	beqz	a5,8000491c <.L27>
        return status_uart_no_suitable_baudrate_parameter_found;
80004916:	3e900793          	li	a5,1001
8000491a:	a251                	j	80004a9e <.L44>

8000491c <.L27>:
    }
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
8000491c:	47b2                	lw	a5,12(sp)
8000491e:	4bdc                	lw	a5,20(a5)
80004920:	fe07f713          	andi	a4,a5,-32
        | UART_OSCR_OSC_SET(osc);
80004924:	01b14783          	lbu	a5,27(sp)
80004928:	8bfd                	andi	a5,a5,31
8000492a:	8f5d                	or	a4,a4,a5
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
8000492c:	47b2                	lw	a5,12(sp)
8000492e:	cbd8                	sw	a4,20(a5)
    ptr->DLL = UART_DLL_DLL_SET(div >> 0);
80004930:	01815783          	lhu	a5,24(sp)
80004934:	0ff7f713          	zext.b	a4,a5
80004938:	47b2                	lw	a5,12(sp)
8000493a:	d398                	sw	a4,32(a5)
    ptr->DLM = UART_DLM_DLM_SET(div >> 8);
8000493c:	01815783          	lhu	a5,24(sp)
80004940:	83a1                	srli	a5,a5,0x8
80004942:	0807c7b3          	zext.h	a5,a5
80004946:	0ff7f713          	zext.b	a4,a5
8000494a:	47b2                	lw	a5,12(sp)
8000494c:	d3d8                	sw	a4,36(a5)

    /* DLAB bit needs to be cleared once baudrate is configured */
    tmp = ptr->LCR & (~UART_LCR_DLAB_MASK);
8000494e:	47b2                	lw	a5,12(sp)
80004950:	57dc                	lw	a5,44(a5)
80004952:	f7f7f793          	andi	a5,a5,-129
80004956:	ce3e                	sw	a5,28(sp)

    tmp &= ~(UART_LCR_SPS_MASK | UART_LCR_EPS_MASK | UART_LCR_PEN_MASK);
80004958:	47f2                	lw	a5,28(sp)
8000495a:	fc77f793          	andi	a5,a5,-57
8000495e:	ce3e                	sw	a5,28(sp)
    switch (config->parity) {
80004960:	47a2                	lw	a5,8(sp)
80004962:	00a7c783          	lbu	a5,10(a5)
80004966:	4711                	li	a4,4
80004968:	02f76d63          	bltu	a4,a5,800049a2 <.L29>
8000496c:	00279713          	slli	a4,a5,0x2
80004970:	9c018793          	addi	a5,gp,-1600 # 80003258 <.L31>
80004974:	97ba                	add	a5,a5,a4
80004976:	439c                	lw	a5,0(a5)
80004978:	8782                	jr	a5

8000497a <.L34>:
    case parity_none:
        break;
    case parity_odd:
        tmp |= UART_LCR_PEN_MASK;
8000497a:	47f2                	lw	a5,28(sp)
8000497c:	0087e793          	ori	a5,a5,8
80004980:	ce3e                	sw	a5,28(sp)
        break;
80004982:	a01d                	j	800049a8 <.L36>

80004984 <.L33>:
    case parity_even:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_EPS_MASK;
80004984:	47f2                	lw	a5,28(sp)
80004986:	0187e793          	ori	a5,a5,24
8000498a:	ce3e                	sw	a5,28(sp)
        break;
8000498c:	a831                	j	800049a8 <.L36>

8000498e <.L32>:
    case parity_always_1:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_SPS_MASK;
8000498e:	47f2                	lw	a5,28(sp)
80004990:	0287e793          	ori	a5,a5,40
80004994:	ce3e                	sw	a5,28(sp)
        break;
80004996:	a809                	j	800049a8 <.L36>

80004998 <.L30>:
    case parity_always_0:
        tmp |= UART_LCR_EPS_MASK | UART_LCR_PEN_MASK
80004998:	47f2                	lw	a5,28(sp)
8000499a:	0387e793          	ori	a5,a5,56
8000499e:	ce3e                	sw	a5,28(sp)
            | UART_LCR_SPS_MASK;
        break;
800049a0:	a021                	j	800049a8 <.L36>

800049a2 <.L29>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
800049a2:	4789                	li	a5,2
800049a4:	a8ed                	j	80004a9e <.L44>

800049a6 <.L45>:
        break;
800049a6:	0001                	nop

800049a8 <.L36>:
    }

    tmp &= ~(UART_LCR_STB_MASK | UART_LCR_WLS_MASK);
800049a8:	47f2                	lw	a5,28(sp)
800049aa:	9be1                	andi	a5,a5,-8
800049ac:	ce3e                	sw	a5,28(sp)
    switch (config->num_of_stop_bits) {
800049ae:	47a2                	lw	a5,8(sp)
800049b0:	0087c783          	lbu	a5,8(a5)
800049b4:	4709                	li	a4,2
800049b6:	00e78e63          	beq	a5,a4,800049d2 <.L37>
800049ba:	4709                	li	a4,2
800049bc:	02f74663          	blt	a4,a5,800049e8 <.L38>
800049c0:	c795                	beqz	a5,800049ec <.L46>
800049c2:	4705                	li	a4,1
800049c4:	02e79263          	bne	a5,a4,800049e8 <.L38>
    case stop_bits_1:
        break;
    case stop_bits_1_5:
        tmp |= UART_LCR_STB_MASK;
800049c8:	47f2                	lw	a5,28(sp)
800049ca:	0047e793          	ori	a5,a5,4
800049ce:	ce3e                	sw	a5,28(sp)
        break;
800049d0:	a839                	j	800049ee <.L41>

800049d2 <.L37>:
    case stop_bits_2:
        if (config->word_length < word_length_6_bits) {
800049d2:	47a2                	lw	a5,8(sp)
800049d4:	0097c783          	lbu	a5,9(a5)
800049d8:	e399                	bnez	a5,800049de <.L42>
            /* invalid configuration */
            return status_invalid_argument;
800049da:	4789                	li	a5,2
800049dc:	a0c9                	j	80004a9e <.L44>

800049de <.L42>:
        }
        tmp |= UART_LCR_STB_MASK;
800049de:	47f2                	lw	a5,28(sp)
800049e0:	0047e793          	ori	a5,a5,4
800049e4:	ce3e                	sw	a5,28(sp)
        break;
800049e6:	a021                	j	800049ee <.L41>

800049e8 <.L38>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
800049e8:	4789                	li	a5,2
800049ea:	a855                	j	80004a9e <.L44>

800049ec <.L46>:
        break;
800049ec:	0001                	nop

800049ee <.L41>:
    }

    ptr->LCR = tmp | UART_LCR_WLS_SET(config->word_length);
800049ee:	47a2                	lw	a5,8(sp)
800049f0:	0097c783          	lbu	a5,9(a5)
800049f4:	0037f713          	andi	a4,a5,3
800049f8:	47f2                	lw	a5,28(sp)
800049fa:	8f5d                	or	a4,a4,a5
800049fc:	47b2                	lw	a5,12(sp)
800049fe:	d7d8                	sw	a4,44(a5)

#if defined(HPM_IP_FEATURE_UART_FINE_FIFO_THRLD) && (HPM_IP_FEATURE_UART_FINE_FIFO_THRLD == 1)
    /* reset TX and RX fifo */
    ptr->FCRR = UART_FCRR_TFIFORST_MASK | UART_FCRR_RFIFORST_MASK;
80004a00:	47b2                	lw	a5,12(sp)
80004a02:	4719                	li	a4,6
80004a04:	cf98                	sw	a4,24(a5)
    /* Enable FIFO */
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
        | UART_FCRR_FIFOE_SET(config->fifo_enable)
80004a06:	47a2                	lw	a5,8(sp)
80004a08:	00e7c783          	lbu	a5,14(a5)
80004a0c:	86be                	mv	a3,a5
        | UART_FCRR_TFIFOT4_SET(config->tx_fifo_level)
80004a0e:	47a2                	lw	a5,8(sp)
80004a10:	00b7c783          	lbu	a5,11(a5)
80004a14:	01079713          	slli	a4,a5,0x10
80004a18:	001f07b7          	lui	a5,0x1f0
80004a1c:	8ff9                	and	a5,a5,a4
80004a1e:	00f6e733          	or	a4,a3,a5
        | UART_FCRR_RFIFOT4_SET(config->rx_fifo_level)
80004a22:	47a2                	lw	a5,8(sp)
80004a24:	00c7c783          	lbu	a5,12(a5) # 1f000c <__AXI_SRAM_segment_size__+0x17000c>
80004a28:	00879693          	slli	a3,a5,0x8
80004a2c:	6789                	lui	a5,0x2
80004a2e:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80004a32:	8ff5                	and	a5,a5,a3
80004a34:	8f5d                	or	a4,a4,a5
#if defined(HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT) && (HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT == 1)
        | UART_FCRR_TMOUT_RXDMA_DIS_MASK /**< disable RX timeout trigger dma */
#endif
        | UART_FCRR_DMAE_SET(config->dma_enable);
80004a36:	47a2                	lw	a5,8(sp)
80004a38:	00d7c783          	lbu	a5,13(a5)
80004a3c:	078e                	slli	a5,a5,0x3
80004a3e:	8ba1                	andi	a5,a5,8
80004a40:	8f5d                	or	a4,a4,a5
80004a42:	008007b7          	lui	a5,0x800
80004a46:	8f5d                	or	a4,a4,a5
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
80004a48:	47b2                	lw	a5,12(sp)
80004a4a:	cf98                	sw	a4,24(a5)
    ptr->FCR = tmp;
    /* store FCR register value */
    ptr->GPR = tmp;
#endif

    uart_modem_config(ptr, &config->modem_config);
80004a4c:	47a2                	lw	a5,8(sp)
80004a4e:	07bd                	addi	a5,a5,15 # 80000f <__DLM_segment_end__+0x5c000f>
80004a50:	85be                	mv	a1,a5
80004a52:	4532                	lw	a0,12(sp)
80004a54:	19e030ef          	jal	80007bf2 <uart_modem_config>

#if defined(HPM_IP_FEATURE_UART_RX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_RX_IDLE_DETECT == 1)
    uart_init_rxline_idle_detection(ptr, config->rxidle_config);
80004a58:	47a2                	lw	a5,8(sp)
80004a5a:	0127d703          	lhu	a4,18(a5)
80004a5e:	0147d783          	lhu	a5,20(a5)
80004a62:	07c2                	slli	a5,a5,0x10
80004a64:	8fd9                	or	a5,a5,a4
80004a66:	873e                	mv	a4,a5
80004a68:	85ba                	mv	a1,a4
80004a6a:	4532                	lw	a0,12(sp)
80004a6c:	52e030ef          	jal	80007f9a <uart_init_rxline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
    uart_init_txline_idle_detection(ptr, config->txidle_config);
80004a70:	47a2                	lw	a5,8(sp)
80004a72:	0167d703          	lhu	a4,22(a5)
80004a76:	0187d783          	lhu	a5,24(a5)
80004a7a:	07c2                	slli	a5,a5,0x10
80004a7c:	8fd9                	or	a5,a5,a4
80004a7e:	873e                	mv	a4,a5
80004a80:	85ba                	mv	a1,a4
80004a82:	4532                	lw	a0,12(sp)
80004a84:	2885                	jal	80004af4 <uart_init_txline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_RX_EN) && (HPM_IP_FEATURE_UART_RX_EN == 1)
    if (config->rx_enable) {
80004a86:	47a2                	lw	a5,8(sp)
80004a88:	01a7c783          	lbu	a5,26(a5)
80004a8c:	cb81                	beqz	a5,80004a9c <.L43>
        ptr->IDLE_CFG |= UART_IDLE_CFG_RXEN_MASK;
80004a8e:	47b2                	lw	a5,12(sp)
80004a90:	43d8                	lw	a4,4(a5)
80004a92:	28b01793          	bseti	a5,zero,0xb
80004a96:	8f5d                	or	a4,a4,a5
80004a98:	47b2                	lw	a5,12(sp)
80004a9a:	c3d8                	sw	a4,4(a5)

80004a9c <.L43>:
    }
#endif
    return status_success;
80004a9c:	4781                	li	a5,0

80004a9e <.L44>:
}
80004a9e:	853e                	mv	a0,a5
80004aa0:	50b2                	lw	ra,44(sp)
80004aa2:	6145                	addi	sp,sp,48
80004aa4:	8082                	ret

Disassembly of section .text.uart_send_byte:

80004aa6 <uart_send_byte>:

    return status_success;
}

hpm_stat_t uart_send_byte(UART_Type *ptr, uint8_t c)
{
80004aa6:	1101                	addi	sp,sp,-32
80004aa8:	c62a                	sw	a0,12(sp)
80004aaa:	87ae                	mv	a5,a1
80004aac:	00f105a3          	sb	a5,11(sp)
    uint32_t retry = 0;
80004ab0:	ce02                	sw	zero,28(sp)

    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80004ab2:	a811                	j	80004ac6 <.L52>

80004ab4 <.L55>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80004ab4:	4772                	lw	a4,28(sp)
80004ab6:	6785                	lui	a5,0x1
80004ab8:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80004abc:	00e7eb63          	bltu	a5,a4,80004ad2 <.L58>
            break;
        }
        retry++;
80004ac0:	47f2                	lw	a5,28(sp)
80004ac2:	0785                	addi	a5,a5,1
80004ac4:	ce3e                	sw	a5,28(sp)

80004ac6 <.L52>:
    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80004ac6:	47b2                	lw	a5,12(sp)
80004ac8:	5bdc                	lw	a5,52(a5)
80004aca:	0207f793          	andi	a5,a5,32
80004ace:	d3fd                	beqz	a5,80004ab4 <.L55>
80004ad0:	a011                	j	80004ad4 <.L54>

80004ad2 <.L58>:
            break;
80004ad2:	0001                	nop

80004ad4 <.L54>:
    }

    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80004ad4:	4772                	lw	a4,28(sp)
80004ad6:	6785                	lui	a5,0x1
80004ad8:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80004adc:	00e7f463          	bgeu	a5,a4,80004ae4 <.L56>
        return status_timeout;
80004ae0:	478d                	li	a5,3
80004ae2:	a031                	j	80004aee <.L57>

80004ae4 <.L56>:
    }

    ptr->THR = UART_THR_THR_SET(c);
80004ae4:	00b14703          	lbu	a4,11(sp)
80004ae8:	47b2                	lw	a5,12(sp)
80004aea:	d398                	sw	a4,32(a5)
    return status_success;
80004aec:	4781                	li	a5,0

80004aee <.L57>:
}
80004aee:	853e                	mv	a0,a5
80004af0:	6105                	addi	sp,sp,32
80004af2:	8082                	ret

Disassembly of section .text.uart_init_txline_idle_detection:

80004af4 <uart_init_txline_idle_detection>:
}
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
hpm_stat_t uart_init_txline_idle_detection(UART_Type *ptr, uart_rxline_idle_config_t txidle_config)
{
80004af4:	1101                	addi	sp,sp,-32
80004af6:	ce06                	sw	ra,28(sp)
80004af8:	c62a                	sw	a0,12(sp)
80004afa:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_TX_IDLE_EN_MASK
80004afc:	47b2                	lw	a5,12(sp)
80004afe:	43d8                	lw	a4,4(a5)
80004b00:	fc0107b7          	lui	a5,0xfc010
80004b04:	17fd                	addi	a5,a5,-1 # fc00ffff <__AHB_SRAM_segment_end__+0xbe07fff>
80004b06:	8f7d                	and	a4,a4,a5
80004b08:	47b2                	lw	a5,12(sp)
80004b0a:	c3d8                	sw	a4,4(a5)
                    | UART_IDLE_CFG_TX_IDLE_THR_MASK
                    | UART_IDLE_CFG_TX_IDLE_COND_MASK);
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80004b0c:	47b2                	lw	a5,12(sp)
80004b0e:	43d8                	lw	a4,4(a5)
80004b10:	00814783          	lbu	a5,8(sp)
80004b14:	01879693          	slli	a3,a5,0x18
80004b18:	010007b7          	lui	a5,0x1000
80004b1c:	8efd                	and	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_THR_SET(txidle_config.threshold)
80004b1e:	00b14783          	lbu	a5,11(sp)
80004b22:	01079613          	slli	a2,a5,0x10
80004b26:	00ff07b7          	lui	a5,0xff0
80004b2a:	8ff1                	and	a5,a5,a2
80004b2c:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_COND_SET(txidle_config.idle_cond);
80004b2e:	00a14783          	lbu	a5,10(sp)
80004b32:	01979613          	slli	a2,a5,0x19
80004b36:	020007b7          	lui	a5,0x2000
80004b3a:	8ff1                	and	a5,a5,a2
80004b3c:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80004b3e:	8f5d                	or	a4,a4,a5
80004b40:	47b2                	lw	a5,12(sp)
80004b42:	c3d8                	sw	a4,4(a5)

    if (txidle_config.detect_irq_enable) {
80004b44:	00914783          	lbu	a5,9(sp)
80004b48:	c799                	beqz	a5,80004b56 <.L97>
        uart_enable_irq(ptr, uart_intr_tx_line_idle);
80004b4a:	400005b7          	lui	a1,0x40000
80004b4e:	4532                	lw	a0,12(sp)
80004b50:	0fa030ef          	jal	80007c4a <uart_enable_irq>
80004b54:	a031                	j	80004b60 <.L98>

80004b56 <.L97>:
    } else {
        uart_disable_irq(ptr, uart_intr_tx_line_idle);
80004b56:	400005b7          	lui	a1,0x40000
80004b5a:	4532                	lw	a0,12(sp)
80004b5c:	0d2030ef          	jal	80007c2e <uart_disable_irq>

80004b60 <.L98>:
    }

    return status_success;
80004b60:	4781                	li	a5,0
}
80004b62:	853e                	mv	a0,a5
80004b64:	40f2                	lw	ra,28(sp)
80004b66:	6105                	addi	sp,sp,32
80004b68:	8082                	ret

Disassembly of section .text.read_pmp_cfg:

80004b6a <read_pmp_cfg>:

#define PMP_ENTRY_MAX 16
#define PMA_ENTRY_MAX 16

uint32_t read_pmp_cfg(uint32_t idx)
{
80004b6a:	7179                	addi	sp,sp,-48
80004b6c:	c62a                	sw	a0,12(sp)
    uint32_t pmp_cfg = 0;
80004b6e:	d602                	sw	zero,44(sp)
    switch (idx) {
80004b70:	4732                	lw	a4,12(sp)
80004b72:	478d                	li	a5,3
80004b74:	04f70763          	beq	a4,a5,80004bc2 <.L2>
80004b78:	4732                	lw	a4,12(sp)
80004b7a:	478d                	li	a5,3
80004b7c:	04e7e963          	bltu	a5,a4,80004bce <.L9>
80004b80:	4732                	lw	a4,12(sp)
80004b82:	4789                	li	a5,2
80004b84:	02f70963          	beq	a4,a5,80004bb6 <.L4>
80004b88:	4732                	lw	a4,12(sp)
80004b8a:	4789                	li	a5,2
80004b8c:	04e7e163          	bltu	a5,a4,80004bce <.L9>
80004b90:	47b2                	lw	a5,12(sp)
80004b92:	c791                	beqz	a5,80004b9e <.L5>
80004b94:	4732                	lw	a4,12(sp)
80004b96:	4785                	li	a5,1
80004b98:	00f70963          	beq	a4,a5,80004baa <.L6>
    case 3:
        pmp_cfg = read_csr(CSR_PMPCFG3);
        break;
    default:
        /* Do nothing */
        break;
80004b9c:	a80d                	j	80004bce <.L9>

80004b9e <.L5>:
        pmp_cfg = read_csr(CSR_PMPCFG0);
80004b9e:	3a0027f3          	csrr	a5,pmpcfg0
80004ba2:	ce3e                	sw	a5,28(sp)
80004ba4:	47f2                	lw	a5,28(sp)

80004ba6 <.LBE2>:
80004ba6:	d63e                	sw	a5,44(sp)
        break;
80004ba8:	a025                	j	80004bd0 <.L7>

80004baa <.L6>:
        pmp_cfg = read_csr(CSR_PMPCFG1);
80004baa:	3a1027f3          	csrr	a5,pmpcfg1
80004bae:	d03e                	sw	a5,32(sp)
80004bb0:	5782                	lw	a5,32(sp)

80004bb2 <.LBE3>:
80004bb2:	d63e                	sw	a5,44(sp)
        break;
80004bb4:	a831                	j	80004bd0 <.L7>

80004bb6 <.L4>:
        pmp_cfg = read_csr(CSR_PMPCFG2);
80004bb6:	3a2027f3          	csrr	a5,pmpcfg2
80004bba:	d23e                	sw	a5,36(sp)
80004bbc:	5792                	lw	a5,36(sp)

80004bbe <.LBE4>:
80004bbe:	d63e                	sw	a5,44(sp)
        break;
80004bc0:	a801                	j	80004bd0 <.L7>

80004bc2 <.L2>:
        pmp_cfg = read_csr(CSR_PMPCFG3);
80004bc2:	3a3027f3          	csrr	a5,pmpcfg3
80004bc6:	d43e                	sw	a5,40(sp)
80004bc8:	57a2                	lw	a5,40(sp)

80004bca <.LBE5>:
80004bca:	d63e                	sw	a5,44(sp)
        break;
80004bcc:	a011                	j	80004bd0 <.L7>

80004bce <.L9>:
        break;
80004bce:	0001                	nop

80004bd0 <.L7>:
    }
    return pmp_cfg;
80004bd0:	57b2                	lw	a5,44(sp)
}
80004bd2:	853e                	mv	a0,a5
80004bd4:	6145                	addi	sp,sp,48
80004bd6:	8082                	ret

Disassembly of section .text.write_pmp_addr:

80004bd8 <write_pmp_addr>:
        break;
    }
}

void write_pmp_addr(uint32_t value, uint32_t idx)
{
80004bd8:	1141                	addi	sp,sp,-16
80004bda:	c62a                	sw	a0,12(sp)
80004bdc:	c42e                	sw	a1,8(sp)
    switch (idx) {
80004bde:	4722                	lw	a4,8(sp)
80004be0:	47bd                	li	a5,15
80004be2:	08e7ea63          	bltu	a5,a4,80004c76 <.L38>
80004be6:	47a2                	lw	a5,8(sp)
80004be8:	00279713          	slli	a4,a5,0x2
80004bec:	9d418793          	addi	a5,gp,-1580 # 8000326c <.L21>
80004bf0:	97ba                	add	a5,a5,a4
80004bf2:	439c                	lw	a5,0(a5)
80004bf4:	8782                	jr	a5

80004bf6 <.L36>:
    case 0:
        write_csr(CSR_PMPADDR0, value);
80004bf6:	47b2                	lw	a5,12(sp)
80004bf8:	3b079073          	csrw	pmpaddr0,a5
        break;
80004bfc:	a8b5                	j	80004c78 <.L37>

80004bfe <.L35>:
    case 1:
        write_csr(CSR_PMPADDR1, value);
80004bfe:	47b2                	lw	a5,12(sp)
80004c00:	3b179073          	csrw	pmpaddr1,a5
        break;
80004c04:	a895                	j	80004c78 <.L37>

80004c06 <.L34>:
    case 2:
        write_csr(CSR_PMPADDR2, value);
80004c06:	47b2                	lw	a5,12(sp)
80004c08:	3b279073          	csrw	pmpaddr2,a5
        break;
80004c0c:	a0b5                	j	80004c78 <.L37>

80004c0e <.L33>:
    case 3:
        write_csr(CSR_PMPADDR3, value);
80004c0e:	47b2                	lw	a5,12(sp)
80004c10:	3b379073          	csrw	pmpaddr3,a5
        break;
80004c14:	a095                	j	80004c78 <.L37>

80004c16 <.L32>:
    case 4:
        write_csr(CSR_PMPADDR4, value);
80004c16:	47b2                	lw	a5,12(sp)
80004c18:	3b479073          	csrw	pmpaddr4,a5
        break;
80004c1c:	a8b1                	j	80004c78 <.L37>

80004c1e <.L31>:
    case 5:
        write_csr(CSR_PMPADDR5, value);
80004c1e:	47b2                	lw	a5,12(sp)
80004c20:	3b579073          	csrw	pmpaddr5,a5
        break;
80004c24:	a891                	j	80004c78 <.L37>

80004c26 <.L30>:
    case 6:
        write_csr(CSR_PMPADDR6, value);
80004c26:	47b2                	lw	a5,12(sp)
80004c28:	3b679073          	csrw	pmpaddr6,a5
        break;
80004c2c:	a0b1                	j	80004c78 <.L37>

80004c2e <.L29>:
    case 7:
        write_csr(CSR_PMPADDR7, value);
80004c2e:	47b2                	lw	a5,12(sp)
80004c30:	3b779073          	csrw	pmpaddr7,a5
        break;
80004c34:	a091                	j	80004c78 <.L37>

80004c36 <.L28>:
    case 8:
        write_csr(CSR_PMPADDR8, value);
80004c36:	47b2                	lw	a5,12(sp)
80004c38:	3b879073          	csrw	pmpaddr8,a5
        break;
80004c3c:	a835                	j	80004c78 <.L37>

80004c3e <.L27>:
    case 9:
        write_csr(CSR_PMPADDR9, value);
80004c3e:	47b2                	lw	a5,12(sp)
80004c40:	3b979073          	csrw	pmpaddr9,a5
        break;
80004c44:	a815                	j	80004c78 <.L37>

80004c46 <.L26>:
    case 10:
        write_csr(CSR_PMPADDR10, value);
80004c46:	47b2                	lw	a5,12(sp)
80004c48:	3ba79073          	csrw	pmpaddr10,a5
        break;
80004c4c:	a035                	j	80004c78 <.L37>

80004c4e <.L25>:
    case 11:
        write_csr(CSR_PMPADDR11, value);
80004c4e:	47b2                	lw	a5,12(sp)
80004c50:	3bb79073          	csrw	pmpaddr11,a5
        break;
80004c54:	a015                	j	80004c78 <.L37>

80004c56 <.L24>:
    case 12:
        write_csr(CSR_PMPADDR12, value);
80004c56:	47b2                	lw	a5,12(sp)
80004c58:	3bc79073          	csrw	pmpaddr12,a5
        break;
80004c5c:	a831                	j	80004c78 <.L37>

80004c5e <.L23>:
    case 13:
        write_csr(CSR_PMPADDR13, value);
80004c5e:	47b2                	lw	a5,12(sp)
80004c60:	3bd79073          	csrw	pmpaddr13,a5
        break;
80004c64:	a811                	j	80004c78 <.L37>

80004c66 <.L22>:
    case 14:
        write_csr(CSR_PMPADDR14, value);
80004c66:	47b2                	lw	a5,12(sp)
80004c68:	3be79073          	csrw	pmpaddr14,a5
        break;
80004c6c:	a031                	j	80004c78 <.L37>

80004c6e <.L20>:
    case 15:
        write_csr(CSR_PMPADDR15, value);
80004c6e:	47b2                	lw	a5,12(sp)
80004c70:	3bf79073          	csrw	pmpaddr15,a5
        break;
80004c74:	a011                	j	80004c78 <.L37>

80004c76 <.L38>:
    default:
        /* Do nothing */
        break;
80004c76:	0001                	nop

80004c78 <.L37>:
    }
}
80004c78:	0001                	nop
80004c7a:	0141                	addi	sp,sp,16
80004c7c:	8082                	ret

Disassembly of section .text.read_pma_cfg:

80004c7e <read_pma_cfg>:
    return status_success;
}

#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
uint32_t read_pma_cfg(uint32_t idx)
{
80004c7e:	7179                	addi	sp,sp,-48
80004c80:	c62a                	sw	a0,12(sp)
    uint32_t pma_cfg = 0;
80004c82:	d602                	sw	zero,44(sp)
    switch (idx) {
80004c84:	4732                	lw	a4,12(sp)
80004c86:	478d                	li	a5,3
80004c88:	04f70763          	beq	a4,a5,80004cd6 <.L73>
80004c8c:	4732                	lw	a4,12(sp)
80004c8e:	478d                	li	a5,3
80004c90:	04e7e963          	bltu	a5,a4,80004ce2 <.L80>
80004c94:	4732                	lw	a4,12(sp)
80004c96:	4789                	li	a5,2
80004c98:	02f70963          	beq	a4,a5,80004cca <.L75>
80004c9c:	4732                	lw	a4,12(sp)
80004c9e:	4789                	li	a5,2
80004ca0:	04e7e163          	bltu	a5,a4,80004ce2 <.L80>
80004ca4:	47b2                	lw	a5,12(sp)
80004ca6:	c791                	beqz	a5,80004cb2 <.L76>
80004ca8:	4732                	lw	a4,12(sp)
80004caa:	4785                	li	a5,1
80004cac:	00f70963          	beq	a4,a5,80004cbe <.L77>
    case 3:
        pma_cfg = read_csr(CSR_PMACFG3);
        break;
    default:
        /* Do nothing */
        break;
80004cb0:	a80d                	j	80004ce2 <.L80>

80004cb2 <.L76>:
        pma_cfg = read_csr(CSR_PMACFG0);
80004cb2:	bc0027f3          	csrr	a5,0xbc0
80004cb6:	ce3e                	sw	a5,28(sp)
80004cb8:	47f2                	lw	a5,28(sp)

80004cba <.LBE24>:
80004cba:	d63e                	sw	a5,44(sp)
        break;
80004cbc:	a025                	j	80004ce4 <.L78>

80004cbe <.L77>:
        pma_cfg = read_csr(CSR_PMACFG1);
80004cbe:	bc1027f3          	csrr	a5,0xbc1
80004cc2:	d03e                	sw	a5,32(sp)
80004cc4:	5782                	lw	a5,32(sp)

80004cc6 <.LBE25>:
80004cc6:	d63e                	sw	a5,44(sp)
        break;
80004cc8:	a831                	j	80004ce4 <.L78>

80004cca <.L75>:
        pma_cfg = read_csr(CSR_PMACFG2);
80004cca:	bc2027f3          	csrr	a5,0xbc2
80004cce:	d23e                	sw	a5,36(sp)
80004cd0:	5792                	lw	a5,36(sp)

80004cd2 <.LBE26>:
80004cd2:	d63e                	sw	a5,44(sp)
        break;
80004cd4:	a801                	j	80004ce4 <.L78>

80004cd6 <.L73>:
        pma_cfg = read_csr(CSR_PMACFG3);
80004cd6:	bc3027f3          	csrr	a5,0xbc3
80004cda:	d43e                	sw	a5,40(sp)
80004cdc:	57a2                	lw	a5,40(sp)

80004cde <.LBE27>:
80004cde:	d63e                	sw	a5,44(sp)
        break;
80004ce0:	a011                	j	80004ce4 <.L78>

80004ce2 <.L80>:
        break;
80004ce2:	0001                	nop

80004ce4 <.L78>:
    }
    return pma_cfg;
80004ce4:	57b2                	lw	a5,44(sp)
}
80004ce6:	853e                	mv	a0,a5
80004ce8:	6145                	addi	sp,sp,48
80004cea:	8082                	ret

Disassembly of section .text.write_pma_addr:

80004cec <write_pma_addr>:
        /* Do nothing */
        break;
    }
}
void write_pma_addr(uint32_t value, uint32_t idx)
{
80004cec:	1141                	addi	sp,sp,-16
80004cee:	c62a                	sw	a0,12(sp)
80004cf0:	c42e                	sw	a1,8(sp)
    switch (idx) {
80004cf2:	4722                	lw	a4,8(sp)
80004cf4:	47bd                	li	a5,15
80004cf6:	08e7ea63          	bltu	a5,a4,80004d8a <.L109>
80004cfa:	47a2                	lw	a5,8(sp)
80004cfc:	00279713          	slli	a4,a5,0x2
80004d00:	a1418793          	addi	a5,gp,-1516 # 800032ac <.L92>
80004d04:	97ba                	add	a5,a5,a4
80004d06:	439c                	lw	a5,0(a5)
80004d08:	8782                	jr	a5

80004d0a <.L107>:
    case 0:
        write_csr(CSR_PMAADDR0, value);
80004d0a:	47b2                	lw	a5,12(sp)
80004d0c:	bd079073          	csrw	0xbd0,a5
        break;
80004d10:	a8b5                	j	80004d8c <.L108>

80004d12 <.L106>:
    case 1:
        write_csr(CSR_PMAADDR1, value);
80004d12:	47b2                	lw	a5,12(sp)
80004d14:	bd179073          	csrw	0xbd1,a5
        break;
80004d18:	a895                	j	80004d8c <.L108>

80004d1a <.L105>:
    case 2:
        write_csr(CSR_PMAADDR2, value);
80004d1a:	47b2                	lw	a5,12(sp)
80004d1c:	bd279073          	csrw	0xbd2,a5
        break;
80004d20:	a0b5                	j	80004d8c <.L108>

80004d22 <.L104>:
    case 3:
        write_csr(CSR_PMAADDR3, value);
80004d22:	47b2                	lw	a5,12(sp)
80004d24:	bd379073          	csrw	0xbd3,a5
        break;
80004d28:	a095                	j	80004d8c <.L108>

80004d2a <.L103>:
    case 4:
        write_csr(CSR_PMAADDR4, value);
80004d2a:	47b2                	lw	a5,12(sp)
80004d2c:	bd479073          	csrw	0xbd4,a5
        break;
80004d30:	a8b1                	j	80004d8c <.L108>

80004d32 <.L102>:
    case 5:
        write_csr(CSR_PMAADDR5, value);
80004d32:	47b2                	lw	a5,12(sp)
80004d34:	bd579073          	csrw	0xbd5,a5
        break;
80004d38:	a891                	j	80004d8c <.L108>

80004d3a <.L101>:
    case 6:
        write_csr(CSR_PMAADDR6, value);
80004d3a:	47b2                	lw	a5,12(sp)
80004d3c:	bd679073          	csrw	0xbd6,a5
        break;
80004d40:	a0b1                	j	80004d8c <.L108>

80004d42 <.L100>:
    case 7:
        write_csr(CSR_PMAADDR7, value);
80004d42:	47b2                	lw	a5,12(sp)
80004d44:	bd779073          	csrw	0xbd7,a5
        break;
80004d48:	a091                	j	80004d8c <.L108>

80004d4a <.L99>:
    case 8:
        write_csr(CSR_PMAADDR8, value);
80004d4a:	47b2                	lw	a5,12(sp)
80004d4c:	bd879073          	csrw	0xbd8,a5
        break;
80004d50:	a835                	j	80004d8c <.L108>

80004d52 <.L98>:
    case 9:
        write_csr(CSR_PMAADDR9, value);
80004d52:	47b2                	lw	a5,12(sp)
80004d54:	bd979073          	csrw	0xbd9,a5
        break;
80004d58:	a815                	j	80004d8c <.L108>

80004d5a <.L97>:
    case 10:
        write_csr(CSR_PMAADDR10, value);
80004d5a:	47b2                	lw	a5,12(sp)
80004d5c:	bda79073          	csrw	0xbda,a5
        break;
80004d60:	a035                	j	80004d8c <.L108>

80004d62 <.L96>:
    case 11:
        write_csr(CSR_PMAADDR11, value);
80004d62:	47b2                	lw	a5,12(sp)
80004d64:	bdb79073          	csrw	0xbdb,a5
        break;
80004d68:	a015                	j	80004d8c <.L108>

80004d6a <.L95>:
    case 12:
        write_csr(CSR_PMAADDR12, value);
80004d6a:	47b2                	lw	a5,12(sp)
80004d6c:	bdc79073          	csrw	0xbdc,a5
        break;
80004d70:	a831                	j	80004d8c <.L108>

80004d72 <.L94>:
    case 13:
        write_csr(CSR_PMAADDR13, value);
80004d72:	47b2                	lw	a5,12(sp)
80004d74:	bdd79073          	csrw	0xbdd,a5
        break;
80004d78:	a811                	j	80004d8c <.L108>

80004d7a <.L93>:
    case 14:
        write_csr(CSR_PMAADDR14, value);
80004d7a:	47b2                	lw	a5,12(sp)
80004d7c:	bde79073          	csrw	0xbde,a5
        break;
80004d80:	a031                	j	80004d8c <.L108>

80004d82 <.L91>:
    case 15:
        write_csr(CSR_PMAADDR15, value);
80004d82:	47b2                	lw	a5,12(sp)
80004d84:	bdf79073          	csrw	0xbdf,a5
        break;
80004d88:	a011                	j	80004d8c <.L108>

80004d8a <.L109>:
    default:
        /* Do nothing */
        break;
80004d8a:	0001                	nop

80004d8c <.L108>:
    }
}
80004d8c:	0001                	nop
80004d8e:	0141                	addi	sp,sp,16
80004d90:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80004d92 <pwmv2_shadow_register_unlock>:
{
80004d92:	1141                	addi	sp,sp,-16
80004d94:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80004d96:	47b2                	lw	a5,12(sp)
80004d98:	b0382737          	lui	a4,0xb0382
80004d9c:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80004da0:	c398                	sw	a4,0(a5)
}
80004da2:	0001                	nop
80004da4:	0141                	addi	sp,sp,16
80004da6:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_trigmux:

80004da8 <pwmv2_select_cmp_trigmux>:
{
80004da8:	1141                	addi	sp,sp,-16
80004daa:	c62a                	sw	a0,12(sp)
80004dac:	87ae                	mv	a5,a1
80004dae:	8732                	mv	a4,a2
80004db0:	00f105a3          	sb	a5,11(sp)
80004db4:	87ba                	mv	a5,a4
80004db6:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_TRIG_SEL_MASK) | PWMV2_CMP_CFG_CMP_TRIG_SEL_SET(trig_index);
80004dba:	00b14783          	lbu	a5,11(sp)
80004dbe:	4732                	lw	a4,12(sp)
80004dc0:	08078793          	addi	a5,a5,128 # 2000080 <_extram_size+0x80>
80004dc4:	0792                	slli	a5,a5,0x4
80004dc6:	97ba                	add	a5,a5,a4
80004dc8:	4398                	lw	a4,0(a5)
80004dca:	900007b7          	lui	a5,0x90000
80004dce:	17fd                	addi	a5,a5,-1 # 8fffffff <__FLASH_segment_end__+0xeffffff>
80004dd0:	00f776b3          	and	a3,a4,a5
80004dd4:	00a14783          	lbu	a5,10(sp)
80004dd8:	01c79713          	slli	a4,a5,0x1c
80004ddc:	700007b7          	lui	a5,0x70000
80004de0:	8f7d                	and	a4,a4,a5
80004de2:	00b14783          	lbu	a5,11(sp)
80004de6:	8f55                	or	a4,a4,a3
80004de8:	46b2                	lw	a3,12(sp)
80004dea:	08078793          	addi	a5,a5,128 # 70000080 <_extram_size+0x6e000080>
80004dee:	0792                	slli	a5,a5,0x4
80004df0:	97b6                	add	a5,a5,a3
80004df2:	c398                	sw	a4,0(a5)
}
80004df4:	0001                	nop
80004df6:	0141                	addi	sp,sp,16
80004df8:	8082                	ret

Disassembly of section .text.pwmv2_cmp_update_trig_time:

80004dfa <pwmv2_cmp_update_trig_time>:
{
80004dfa:	1141                	addi	sp,sp,-16
80004dfc:	c62a                	sw	a0,12(sp)
80004dfe:	87ae                	mv	a5,a1
80004e00:	8732                	mv	a4,a2
80004e02:	00f105a3          	sb	a5,11(sp)
80004e06:	87ba                	mv	a5,a4
80004e08:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_UPDATE_TIME_MASK) | PWMV2_CMP_CFG_CMP_UPDATE_TIME_SET(trig_time);
80004e0c:	00b14783          	lbu	a5,11(sp)
80004e10:	4732                	lw	a4,12(sp)
80004e12:	08078793          	addi	a5,a5,128
80004e16:	0792                	slli	a5,a5,0x4
80004e18:	97ba                	add	a5,a5,a4
80004e1a:	4398                	lw	a4,0(a5)
80004e1c:	f90007b7          	lui	a5,0xf9000
80004e20:	17fd                	addi	a5,a5,-1 # f8ffffff <__AHB_SRAM_segment_end__+0x8df7fff>
80004e22:	00f776b3          	and	a3,a4,a5
80004e26:	00a14783          	lbu	a5,10(sp)
80004e2a:	01879713          	slli	a4,a5,0x18
80004e2e:	070007b7          	lui	a5,0x7000
80004e32:	8f7d                	and	a4,a4,a5
80004e34:	00b14783          	lbu	a5,11(sp)
80004e38:	8f55                	or	a4,a4,a3
80004e3a:	46b2                	lw	a3,12(sp)
80004e3c:	08078793          	addi	a5,a5,128 # 7000080 <_extram_size+0x5000080>
80004e40:	0792                	slli	a5,a5,0x4
80004e42:	97b6                	add	a5,a5,a3
80004e44:	c398                	sw	a4,0(a5)
}
80004e46:	0001                	nop
80004e48:	0141                	addi	sp,sp,16
80004e4a:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80004e4c <pwmv2_select_cmp_source>:
{
80004e4c:	1141                	addi	sp,sp,-16
80004e4e:	c62a                	sw	a0,12(sp)
80004e50:	87ae                	mv	a5,a1
80004e52:	8736                	mv	a4,a3
80004e54:	00f105a3          	sb	a5,11(sp)
80004e58:	87b2                	mv	a5,a2
80004e5a:	00f10523          	sb	a5,10(sp)
80004e5e:	87ba                	mv	a5,a4
80004e60:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
80004e64:	00b14783          	lbu	a5,11(sp)
80004e68:	4732                	lw	a4,12(sp)
80004e6a:	08078793          	addi	a5,a5,128
80004e6e:	0792                	slli	a5,a5,0x4
80004e70:	97ba                	add	a5,a5,a4
80004e72:	4398                	lw	a4,0(a5)
80004e74:	ffc107b7          	lui	a5,0xffc10
80004e78:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
80004e7a:	00f776b3          	and	a3,a4,a5
80004e7e:	00a14703          	lbu	a4,10(sp)
80004e82:	00914783          	lbu	a5,9(sp)
80004e86:	97ba                	add	a5,a5,a4
80004e88:	01079713          	slli	a4,a5,0x10
80004e8c:	003f07b7          	lui	a5,0x3f0
80004e90:	8f7d                	and	a4,a4,a5
80004e92:	00b14783          	lbu	a5,11(sp)
80004e96:	8f55                	or	a4,a4,a3
80004e98:	46b2                	lw	a3,12(sp)
80004e9a:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80004e9e:	0792                	slli	a5,a5,0x4
80004ea0:	97b6                	add	a5,a5,a3
80004ea2:	c398                	sw	a4,0(a5)
}
80004ea4:	0001                	nop
80004ea6:	0141                	addi	sp,sp,16
80004ea8:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80004eaa <pwmv2_cmp_select_counter>:
{
80004eaa:	1141                	addi	sp,sp,-16
80004eac:	c62a                	sw	a0,12(sp)
80004eae:	87ae                	mv	a5,a1
80004eb0:	8732                	mv	a4,a2
80004eb2:	00f105a3          	sb	a5,11(sp)
80004eb6:	87ba                	mv	a5,a4
80004eb8:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80004ebc:	00b14703          	lbu	a4,11(sp)
80004ec0:	47bd                	li	a5,15
80004ec2:	02e7fc63          	bgeu	a5,a4,80004efa <.L10>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80004ec6:	00b14783          	lbu	a5,11(sp)
80004eca:	4732                	lw	a4,12(sp)
80004ecc:	08078793          	addi	a5,a5,128
80004ed0:	0792                	slli	a5,a5,0x4
80004ed2:	97ba                	add	a5,a5,a4
80004ed4:	4398                	lw	a4,0(a5)
80004ed6:	77d1                	lui	a5,0xffff4
80004ed8:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80004eda:	00f776b3          	and	a3,a4,a5
80004ede:	00a14783          	lbu	a5,10(sp)
80004ee2:	07ba                	slli	a5,a5,0xe
80004ee4:	0807c733          	zext.h	a4,a5
80004ee8:	00b14783          	lbu	a5,11(sp)
80004eec:	8f55                	or	a4,a4,a3
80004eee:	46b2                	lw	a3,12(sp)
80004ef0:	08078793          	addi	a5,a5,128
80004ef4:	0792                	slli	a5,a5,0x4
80004ef6:	97b6                	add	a5,a5,a3
80004ef8:	c398                	sw	a4,0(a5)

80004efa <.L10>:
}
80004efa:	0001                	nop
80004efc:	0141                	addi	sp,sp,16
80004efe:	8082                	ret

Disassembly of section .text.pwmv2_config_async_fault_source:

80004f00 <pwmv2_config_async_fault_source>:
        pwmv2_shadow_register_lock(pwm_x);
    }
}

void pwmv2_config_async_fault_source(PWMV2_Type *pwm_x, pwm_channel_t index, pwmv2_async_fault_source_config_t *config)
{
80004f00:	1141                	addi	sp,sp,-16
80004f02:	c62a                	sw	a0,12(sp)
80004f04:	87ae                	mv	a5,a1
80004f06:	c232                	sw	a2,4(sp)
80004f08:	00f105a3          	sb	a5,11(sp)
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80004f0c:	00b14783          	lbu	a5,11(sp)
80004f10:	4732                	lw	a4,12(sp)
80004f12:	07c1                	addi	a5,a5,16
80004f14:	0792                	slli	a5,a5,0x4
80004f16:	97ba                	add	a5,a5,a4
80004f18:	4398                	lw	a4,0(a5)
80004f1a:	77fd                	lui	a5,0xfffff
80004f1c:	0bf78793          	addi	a5,a5,191 # fffff0bf <__AHB_SRAM_segment_end__+0xfdf70bf>
80004f20:	8f7d                	and	a4,a4,a5
        | PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_SET(config->async_signal_from_pad_index)
80004f22:	4792                	lw	a5,4(sp)
80004f24:	0007c783          	lbu	a5,0(a5)
80004f28:	00879693          	slli	a3,a5,0x8
80004f2c:	6785                	lui	a5,0x1
80004f2e:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
80004f32:	8ff5                	and	a5,a5,a3
80004f34:	00f766b3          	or	a3,a4,a5
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
80004f38:	4792                	lw	a5,4(sp)
80004f3a:	0017c783          	lbu	a5,1(a5)
80004f3e:	079a                	slli	a5,a5,0x6
80004f40:	0407f713          	andi	a4,a5,64
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80004f44:	00b14783          	lbu	a5,11(sp)
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
80004f48:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80004f4a:	46b2                	lw	a3,12(sp)
80004f4c:	07c1                	addi	a5,a5,16
80004f4e:	0792                	slli	a5,a5,0x4
80004f50:	97b6                	add	a5,a5,a3
80004f52:	c398                	sw	a4,0(a5)
}
80004f54:	0001                	nop
80004f56:	0141                	addi	sp,sp,16
80004f58:	8082                	ret

Disassembly of section .text.pwmv2_config_pwm:

80004f5a <pwmv2_config_pwm>:

void pwmv2_config_pwm(PWMV2_Type *pwm_x, pwm_channel_t index,
                                  pwmv2_config_t *config, bool enable_pair_mode)
{
80004f5a:	1101                	addi	sp,sp,-32
80004f5c:	ce06                	sw	ra,28(sp)
80004f5e:	c62a                	sw	a0,12(sp)
80004f60:	87ae                	mv	a5,a1
80004f62:	c232                	sw	a2,4(sp)
80004f64:	8736                	mv	a4,a3
80004f66:	00f105a3          	sb	a5,11(sp)
80004f6a:	87ba                	mv	a5,a4
80004f6c:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80004f70:	4792                	lw	a5,4(sp)
80004f72:	0047c783          	lbu	a5,4(a5)
80004f76:	01879713          	slli	a4,a5,0x18
80004f7a:	010007b7          	lui	a5,0x1000
80004f7e:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
80004f80:	4792                	lw	a5,4(sp)
80004f82:	0037c783          	lbu	a5,3(a5) # 1000003 <_flash_size+0x3>
80004f86:	0786                	slli	a5,a5,0x1
80004f88:	8b89                	andi	a5,a5,2
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80004f8a:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
80004f8c:	4792                	lw	a5,4(sp)
80004f8e:	0017c783          	lbu	a5,1(a5)
80004f92:	0796                	slli	a5,a5,0x5
80004f94:	0207f793          	andi	a5,a5,32
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
80004f98:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
80004f9a:	4792                	lw	a5,4(sp)
80004f9c:	0027c783          	lbu	a5,2(a5)
80004fa0:	0792                	slli	a5,a5,0x4
80004fa2:	8bc1                	andi	a5,a5,16
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
80004fa4:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80004fa6:	4792                	lw	a5,4(sp)
80004fa8:	0087c783          	lbu	a5,8(a5)
80004fac:	078a                	slli	a5,a5,0x2
80004fae:	8b91                	andi	a5,a5,4
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
80004fb0:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POLARITY_OPT0_SET(config->enable_polarity_shadow);
80004fb2:	4792                	lw	a5,4(sp)
80004fb4:	0057c783          	lbu	a5,5(a5)
80004fb8:	86be                	mv	a3,a5
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80004fba:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80004fbe:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80004fc0:	46b2                	lw	a3,12(sp)
80004fc2:	07c1                	addi	a5,a5,16
80004fc4:	0792                	slli	a5,a5,0x4
80004fc6:	97b6                	add	a5,a5,a3
80004fc8:	c398                	sw	a4,0(a5)
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80004fca:	4792                	lw	a5,4(sp)
80004fcc:	0007c783          	lbu	a5,0(a5)
80004fd0:	01c79713          	slli	a4,a5,0x1c
80004fd4:	100007b7          	lui	a5,0x10000
80004fd8:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80004fda:	4792                	lw	a5,4(sp)
80004fdc:	00f7c783          	lbu	a5,15(a5) # 1000000f <_extram_size+0xe00000f>
80004fe0:	01a79693          	slli	a3,a5,0x1a
80004fe4:	0c0007b7          	lui	a5,0xc000
80004fe8:	8ff5                	and	a5,a5,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80004fea:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80004fec:	4792                	lw	a5,4(sp)
80004fee:	00b7c783          	lbu	a5,11(a5) # c00000b <_extram_size+0xa00000b>
80004ff2:	01879693          	slli	a3,a5,0x18
80004ff6:	030007b7          	lui	a5,0x3000
80004ffa:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80004ffc:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80004ffe:	4792                	lw	a5,4(sp)
80005000:	00c7c783          	lbu	a5,12(a5) # 300000c <_extram_size+0x100000c>
80005004:	01679693          	slli	a3,a5,0x16
80005008:	00c007b7          	lui	a5,0xc00
8000500c:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
8000500e:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
80005010:	00a14783          	lbu	a5,10(sp)
80005014:	01479693          	slli	a3,a5,0x14
80005018:	001007b7          	lui	a5,0x100
8000501c:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
8000501e:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
80005020:	4792                	lw	a5,4(sp)
80005022:	0097c783          	lbu	a5,9(a5) # 100009 <__AXI_SRAM_segment_size__+0x80009>
80005026:	01279693          	slli	a3,a5,0x12
8000502a:	000c07b7          	lui	a5,0xc0
8000502e:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
80005030:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
80005032:	4792                	lw	a5,4(sp)
80005034:	0117c783          	lbu	a5,17(a5) # c0011 <__AXI_SRAM_segment_size__+0x40011>
80005038:	01079693          	slli	a3,a5,0x10
8000503c:	000307b7          	lui	a5,0x30
80005040:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
80005042:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
80005044:	4792                	lw	a5,4(sp)
80005046:	00e7c783          	lbu	a5,14(a5) # 3000e <__AHB_SRAM_segment_size__+0x2800e>
8000504a:	00c79693          	slli	a3,a5,0xc
8000504e:	679d                	lui	a5,0x7
80005050:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
80005052:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
80005054:	4792                	lw	a5,4(sp)
80005056:	0107c783          	lbu	a5,16(a5) # 7010 <__HEAPSIZE__+0x3010>
8000505a:	07a2                	slli	a5,a5,0x8
8000505c:	7007f793          	andi	a5,a5,1792
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
80005060:	00f766b3          	or	a3,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_SEL_SET(config->fault_recovery_trigmux_index);
80005064:	4792                	lw	a5,4(sp)
80005066:	00d7c783          	lbu	a5,13(a5)
8000506a:	0077f713          	andi	a4,a5,7
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
8000506e:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
80005072:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005074:	46b2                	lw	a3,12(sp)
80005076:	07c1                	addi	a5,a5,16
80005078:	0792                	slli	a5,a5,0x4
8000507a:	97b6                	add	a5,a5,a3
8000507c:	c3d8                	sw	a4,4(a5)
    pwmv2_config_async_fault_source(pwm_x, index, &config->async_fault_source);
8000507e:	4792                	lw	a5,4(sp)
80005080:	00678713          	addi	a4,a5,6
80005084:	00b14783          	lbu	a5,11(sp)
80005088:	863a                	mv	a2,a4
8000508a:	85be                	mv	a1,a5
8000508c:	4532                	lw	a0,12(sp)
8000508e:	3d8d                	jal	80004f00 <pwmv2_config_async_fault_source>
    if (enable_pair_mode) {
80005090:	00a14783          	lbu	a5,10(sp)
80005094:	cf99                	beqz	a5,800050b2 <.L28>
        pwmv2_set_dead_area_hrpwm(pwm_x, index, (uint16_t)config->dead_zone_in_half_cycle, config->dead_zone_hrpwm);
80005096:	4792                	lw	a5,4(sp)
80005098:	4bdc                	lw	a5,20(a5)
8000509a:	0807c733          	zext.h	a4,a5
8000509e:	4792                	lw	a5,4(sp)
800050a0:	0187c683          	lbu	a3,24(a5)
800050a4:	00b14783          	lbu	a5,11(sp)
800050a8:	863a                	mv	a2,a4
800050aa:	85be                	mv	a1,a5
800050ac:	4532                	lw	a0,12(sp)
800050ae:	158030ef          	jal	80008206 <pwmv2_set_dead_area_hrpwm>

800050b2 <.L28>:
    }
}
800050b2:	0001                	nop
800050b4:	40f2                	lw	ra,28(sp)
800050b6:	6105                	addi	sp,sp,32
800050b8:	8082                	ret

Disassembly of section .text.adc16_get_default_config:

800050ba <adc16_get_default_config>:
#ifndef ADC16_RETRY_TO_GET_RESULT_COUNT
#define ADC16_RETRY_TO_GET_RESULT_COUNT (100U)
#endif

void adc16_get_default_config(adc16_config_t *config)
{
800050ba:	1141                	addi	sp,sp,-16
800050bc:	c62a                	sw	a0,12(sp)
    config->res                = adc16_res_16_bits;
800050be:	47b2                	lw	a5,12(sp)
800050c0:	4755                	li	a4,21
800050c2:	00e78023          	sb	a4,0(a5)
    config->conv_mode          = adc16_conv_mode_oneshot;
800050c6:	47b2                	lw	a5,12(sp)
800050c8:	000780a3          	sb	zero,1(a5)
    config->adc_clk_div        = adc16_clock_divider_1;
800050cc:	47b2                	lw	a5,12(sp)
800050ce:	4705                	li	a4,1
800050d0:	c3d8                	sw	a4,4(a5)
    config->wait_dis           = true;
800050d2:	47b2                	lw	a5,12(sp)
800050d4:	4705                	li	a4,1
800050d6:	00e784a3          	sb	a4,9(a5)
    config->sel_sync_ahb       = true;
800050da:	47b2                	lw	a5,12(sp)
800050dc:	4705                	li	a4,1
800050de:	00e78523          	sb	a4,10(a5)
    config->port3_realtime     = false;
800050e2:	47b2                	lw	a5,12(sp)
800050e4:	00078423          	sb	zero,8(a5)
    config->adc_ahb_en         = false;
800050e8:	47b2                	lw	a5,12(sp)
800050ea:	000785a3          	sb	zero,11(a5)
}
800050ee:	0001                	nop
800050f0:	0141                	addi	sp,sp,16
800050f2:	8082                	ret

Disassembly of section .text.pcfg_dcdc_switch_to_dcm_mode:

800050f4 <pcfg_dcdc_switch_to_dcm_mode>:
    ptr->DCDC_LPMODE = (ptr->DCDC_LPMODE & ~PCFG_DCDC_LPMODE_STBY_VOLT_MASK) | PCFG_DCDC_LPMODE_STBY_VOLT_SET(mv);
    return stat;
}

void pcfg_dcdc_switch_to_dcm_mode(PCFG_Type *ptr)
{
800050f4:	7139                	addi	sp,sp,-64
800050f6:	c62a                	sw	a0,12(sp)
    const uint8_t pcfc_dcdc_min_duty_cycle[] = {
800050f8:	a5418793          	addi	a5,gp,-1452 # 800032ec <.LC0>
800050fc:	0007a883          	lw	a7,0(a5)
80005100:	0047a803          	lw	a6,4(a5)
80005104:	4788                	lw	a0,8(a5)
80005106:	47cc                	lw	a1,12(a5)
80005108:	4b90                	lw	a2,16(a5)
8000510a:	4bd4                	lw	a3,20(a5)
8000510c:	4f98                	lw	a4,24(a5)
8000510e:	4fdc                	lw	a5,28(a5)
80005110:	ce46                	sw	a7,28(sp)
80005112:	d042                	sw	a6,32(sp)
80005114:	d22a                	sw	a0,36(sp)
80005116:	d42e                	sw	a1,40(sp)
80005118:	d632                	sw	a2,44(sp)
8000511a:	d836                	sw	a3,48(sp)
8000511c:	da3a                	sw	a4,52(sp)
8000511e:	dc3e                	sw	a5,56(sp)
        0x76, 0x78, 0x78, 0x78, 0x78, 0x7A, 0x7A, 0x7A,
        0x7A, 0x7C, 0x7C, 0x7C, 0x7E, 0x7E, 0x7E, 0x7E
    };
    uint16_t voltage;

    ptr->DCDC_MODE |= 0x77000u;
80005120:	47b2                	lw	a5,12(sp)
80005122:	4b98                	lw	a4,16(a5)
80005124:	000777b7          	lui	a5,0x77
80005128:	8f5d                	or	a4,a4,a5
8000512a:	47b2                	lw	a5,12(sp)
8000512c:	cb98                	sw	a4,16(a5)
    ptr->DCDC_ADVMODE = (ptr->DCDC_ADVMODE & ~0x73F0067u) | 0x4120067u;
8000512e:	47b2                	lw	a5,12(sp)
80005130:	5398                	lw	a4,32(a5)
80005132:	f8c107b7          	lui	a5,0xf8c10
80005136:	f9878793          	addi	a5,a5,-104 # f8c0ff98 <__AHB_SRAM_segment_end__+0x8a07f98>
8000513a:	8f7d                	and	a4,a4,a5
8000513c:	041207b7          	lui	a5,0x4120
80005140:	06778793          	addi	a5,a5,103 # 4120067 <_extram_size+0x2120067>
80005144:	8f5d                	or	a4,a4,a5
80005146:	47b2                	lw	a5,12(sp)
80005148:	d398                	sw	a4,32(a5)
    ptr->DCDC_PROT &= ~PCFG_DCDC_PROT_SHORT_CURRENT_MASK;
8000514a:	47b2                	lw	a5,12(sp)
8000514c:	4f9c                	lw	a5,24(a5)
8000514e:	fef7f713          	andi	a4,a5,-17
80005152:	47b2                	lw	a5,12(sp)
80005154:	cf98                	sw	a4,24(a5)
    ptr->DCDC_PROT |= PCFG_DCDC_PROT_DISABLE_SHORT_MASK;
80005156:	47b2                	lw	a5,12(sp)
80005158:	4f9c                	lw	a5,24(a5)
8000515a:	0807e713          	ori	a4,a5,128
8000515e:	47b2                	lw	a5,12(sp)
80005160:	cf98                	sw	a4,24(a5)
    ptr->DCDC_MISC = 0x100000u;
80005162:	47b2                	lw	a5,12(sp)
80005164:	00100737          	lui	a4,0x100
80005168:	d798                	sw	a4,40(a5)
    voltage = PCFG_DCDC_MODE_VOLT_GET(ptr->DCDC_MODE);
8000516a:	47b2                	lw	a5,12(sp)
8000516c:	4b9c                	lw	a5,16(a5)
8000516e:	0807c733          	zext.h	a4,a5
80005172:	6785                	lui	a5,0x1
80005174:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80005176:	8ff9                	and	a5,a5,a4
80005178:	02f11f23          	sh	a5,62(sp)
    voltage = (voltage - 600) / 25;
8000517c:	03e15783          	lhu	a5,62(sp)
80005180:	da878793          	addi	a5,a5,-600
80005184:	51eb8737          	lui	a4,0x51eb8
80005188:	51f70713          	addi	a4,a4,1311 # 51eb851f <_extram_size+0x4feb851f>
8000518c:	02e79733          	mulh	a4,a5,a4
80005190:	870d                	srai	a4,a4,0x3
80005192:	87fd                	srai	a5,a5,0x1f
80005194:	40f707b3          	sub	a5,a4,a5
80005198:	02f11f23          	sh	a5,62(sp)
    ptr->DCDC_ADVPARAM = (ptr->DCDC_ADVPARAM & ~PCFG_DCDC_ADVPARAM_MIN_DUT_MASK) | PCFG_DCDC_ADVPARAM_MIN_DUT_SET(pcfc_dcdc_min_duty_cycle[voltage]);
8000519c:	47b2                	lw	a5,12(sp)
8000519e:	53d8                	lw	a4,36(a5)
800051a0:	77e1                	lui	a5,0xffff8
800051a2:	0ff78793          	addi	a5,a5,255 # ffff80ff <__AHB_SRAM_segment_end__+0xfdf00ff>
800051a6:	8f7d                	and	a4,a4,a5
800051a8:	03e15783          	lhu	a5,62(sp)
800051ac:	04078793          	addi	a5,a5,64
800051b0:	978a                	add	a5,a5,sp
800051b2:	fdc7c783          	lbu	a5,-36(a5)
800051b6:	00879693          	slli	a3,a5,0x8
800051ba:	67a1                	lui	a5,0x8
800051bc:	f0078793          	addi	a5,a5,-256 # 7f00 <__FLASH_segment_used_size__+0x914>
800051c0:	8ff5                	and	a5,a5,a3
800051c2:	8f5d                	or	a4,a4,a5
800051c4:	47b2                	lw	a5,12(sp)
800051c6:	d3d8                	sw	a4,36(a5)
}
800051c8:	0001                	nop
800051ca:	6121                	addi	sp,sp,64
800051cc:	8082                	ret

Disassembly of section .text.qeiv2_config_phmax_phparam:

800051ce <qeiv2_config_phmax_phparam>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] phmax maximum phcnt number, phcnt will rollover to 0 when it upcount to (phmax-1)
 */
static inline void qeiv2_config_phmax_phparam(QEIV2_Type *qeiv2_x, uint32_t phmax)
{
800051ce:	1101                	addi	sp,sp,-32
800051d0:	c62a                	sw	a0,12(sp)
800051d2:	c42e                	sw	a1,8(sp)
    uint32_t tmp;

    if (phmax > 0u) {
800051d4:	47a2                	lw	a5,8(sp)
800051d6:	c781                	beqz	a5,800051de <.L3>
        phmax--;
800051d8:	47a2                	lw	a5,8(sp)
800051da:	17fd                	addi	a5,a5,-1
800051dc:	c43e                	sw	a5,8(sp)

800051de <.L3>:
    }
    qeiv2_x->PHCFG = QEIV2_PHCFG_PHMAX_SET(phmax);
800051de:	47b2                	lw	a5,12(sp)
800051e0:	4722                	lw	a4,8(sp)
800051e2:	c3d8                	sw	a4,4(a5)
    if (phmax == 0u) {
800051e4:	47a2                	lw	a5,8(sp)
800051e6:	e791                	bnez	a5,800051f2 <.L4>
        qeiv2_x->PHASE_PARAM = 0xFFFFFFFFu;
800051e8:	47b2                	lw	a5,12(sp)
800051ea:	577d                	li	a4,-1
800051ec:	22e7a823          	sw	a4,560(a5)
    } else {
        tmp = (0x80000000u / (phmax + 1u));
        tmp <<= 1u;
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
    }
}
800051f0:	a839                	j	8000520e <.L6>

800051f2 <.L4>:
        tmp = (0x80000000u / (phmax + 1u));
800051f2:	47a2                	lw	a5,8(sp)
800051f4:	0785                	addi	a5,a5,1
800051f6:	80000737          	lui	a4,0x80000
800051fa:	02f757b3          	divu	a5,a4,a5
800051fe:	ce3e                	sw	a5,28(sp)
        tmp <<= 1u;
80005200:	47f2                	lw	a5,28(sp)
80005202:	0786                	slli	a5,a5,0x1
80005204:	ce3e                	sw	a5,28(sp)
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
80005206:	47b2                	lw	a5,12(sp)
80005208:	4772                	lw	a4,28(sp)
8000520a:	22e7a823          	sw	a4,560(a5)

8000520e <.L6>:
}
8000520e:	0001                	nop
80005210:	6105                	addi	sp,sp,32
80005212:	8082                	ret

Disassembly of section .text.qeiv2_reset_counter:

80005214 <qeiv2_reset_counter>:
 * @brief reset zcnt, spdcnt and tmrcnt to 0, reset phcnt to phidx.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_reset_counter(QEIV2_Type *qeiv2_x)
{
80005214:	1141                	addi	sp,sp,-16
80005216:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR |= QEIV2_CR_RSTCNT_MASK;
80005218:	47b2                	lw	a5,12(sp)
8000521a:	439c                	lw	a5,0(a5)
8000521c:	0107e713          	ori	a4,a5,16
80005220:	47b2                	lw	a5,12(sp)
80005222:	c398                	sw	a4,0(a5)
}
80005224:	0001                	nop
80005226:	0141                	addi	sp,sp,16
80005228:	8082                	ret

Disassembly of section .text.qeiv2_release_counter:

8000522a <qeiv2_release_counter>:
 * @brief release counter.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_release_counter(QEIV2_Type *qeiv2_x)
{
8000522a:	1141                	addi	sp,sp,-16
8000522c:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR &= ~QEIV2_CR_RSTCNT_MASK;
8000522e:	47b2                	lw	a5,12(sp)
80005230:	439c                	lw	a5,0(a5)
80005232:	fef7f713          	andi	a4,a5,-17
80005236:	47b2                	lw	a5,12(sp)
80005238:	c398                	sw	a4,0(a5)
}
8000523a:	0001                	nop
8000523c:	0141                	addi	sp,sp,16
8000523e:	8082                	ret

Disassembly of section .text.qeiv2_select_spd_tmr_register_content:

80005240 <qeiv2_select_spd_tmr_register_content>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] content @ref qeiv2_spd_tmr_content_t
 */
static inline void qeiv2_select_spd_tmr_register_content(QEIV2_Type *qeiv2_x, qeiv2_spd_tmr_content_t content)
{
80005240:	1141                	addi	sp,sp,-16
80005242:	c62a                	sw	a0,12(sp)
80005244:	87ae                	mv	a5,a1
80005246:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_RD_SEL_MASK) | QEIV2_CR_RD_SEL_SET(content);
8000524a:	47b2                	lw	a5,12(sp)
8000524c:	439c                	lw	a5,0(a5)
8000524e:	ff77f713          	andi	a4,a5,-9
80005252:	00b14783          	lbu	a5,11(sp)
80005256:	078e                	slli	a5,a5,0x3
80005258:	8ba1                	andi	a5,a5,8
8000525a:	8f5d                	or	a4,a4,a5
8000525c:	47b2                	lw	a5,12(sp)
8000525e:	c398                	sw	a4,0(a5)
}
80005260:	0001                	nop
80005262:	0141                	addi	sp,sp,16
80005264:	8082                	ret

Disassembly of section .text.qeiv2_config_mode:

80005266 <qeiv2_config_mode>:
#include "hpm_qeiv2_drv.h"
#include "hpm_enc_pos_drv.h"
#include <assert.h>

void qeiv2_config_mode(QEIV2_Type *qeiv2_x, qeiv2_mode_config_t *config)
{
80005266:	1101                	addi	sp,sp,-32
80005268:	ce06                	sw	ra,28(sp)
8000526a:	c62a                	sw	a0,12(sp)
8000526c:	c42e                	sw	a1,8(sp)
    qeiv2_reset_counter(qeiv2_x);
8000526e:	4532                	lw	a0,12(sp)
80005270:	3755                	jal	80005214 <qeiv2_reset_counter>
    qeiv2_set_work_mode(qeiv2_x, config->work_mode);
80005272:	47a2                	lw	a5,8(sp)
80005274:	0007c783          	lbu	a5,0(a5)
80005278:	85be                	mv	a1,a5
8000527a:	4532                	lw	a0,12(sp)
8000527c:	3b3030ef          	jal	80008e2e <qeiv2_set_work_mode>
    qeiv2_select_spd_tmr_register_content(qeiv2_x, config->spd_tmr_content_sel);
80005280:	47a2                	lw	a5,8(sp)
80005282:	0017c783          	lbu	a5,1(a5)
80005286:	85be                	mv	a1,a5
80005288:	4532                	lw	a0,12(sp)
8000528a:	3f5d                	jal	80005240 <qeiv2_select_spd_tmr_register_content>
    qeiv2_config_z_phase_counter_mode(qeiv2_x, config->z_count_inc_mode);
8000528c:	47a2                	lw	a5,8(sp)
8000528e:	0027c783          	lbu	a5,2(a5)
80005292:	85be                	mv	a1,a5
80005294:	4532                	lw	a0,12(sp)
80005296:	301030ef          	jal	80008d96 <qeiv2_config_z_phase_counter_mode>
    qeiv2_config_phmax_phparam(qeiv2_x, config->phcnt_max);
8000529a:	47a2                	lw	a5,8(sp)
8000529c:	43dc                	lw	a5,4(a5)
8000529e:	85be                	mv	a1,a5
800052a0:	4532                	lw	a0,12(sp)
800052a2:	3735                	jal	800051ce <qeiv2_config_phmax_phparam>
    qeiv2_config_z_phase_calibration(qeiv2_x, config->phcnt_idx, config->z_cali_enable, config->z_cali_ignore_ab);
800052a4:	47a2                	lw	a5,8(sp)
800052a6:	47d8                	lw	a4,12(a5)
800052a8:	47a2                	lw	a5,8(sp)
800052aa:	0087c603          	lbu	a2,8(a5)
800052ae:	47a2                	lw	a5,8(sp)
800052b0:	0097c783          	lbu	a5,9(a5)
800052b4:	86be                	mv	a3,a5
800052b6:	85ba                	mv	a1,a4
800052b8:	4532                	lw	a0,12(sp)
800052ba:	30d030ef          	jal	80008dc6 <qeiv2_config_z_phase_calibration>
    if (config->work_mode == qeiv2_work_mode_abz) {
800052be:	47a2                	lw	a5,8(sp)
800052c0:	0007c783          	lbu	a5,0(a5)
800052c4:	eb91                	bnez	a5,800052d8 <.L33>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
800052c6:	4785                	li	a5,1
800052c8:	4705                	li	a4,1
800052ca:	4681                	li	a3,0
800052cc:	4605                	li	a2,1
800052ce:	4585                	li	a1,1
800052d0:	4532                	lw	a0,12(sp)
800052d2:	381030ef          	jal	80008e52 <qeiv2_config_abz_uvw_signal_edge>
800052d6:	a8a9                	j	80005330 <.L34>

800052d8 <.L33>:
    } else if (config->work_mode == qeiv2_work_mode_pd) {
800052d8:	47a2                	lw	a5,8(sp)
800052da:	0007c703          	lbu	a4,0(a5)
800052de:	4785                	li	a5,1
800052e0:	00f71b63          	bne	a4,a5,800052f6 <.L35>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, false, false, true, true);
800052e4:	4785                	li	a5,1
800052e6:	4705                	li	a4,1
800052e8:	4681                	li	a3,0
800052ea:	4601                	li	a2,0
800052ec:	4585                	li	a1,1
800052ee:	4532                	lw	a0,12(sp)
800052f0:	363030ef          	jal	80008e52 <qeiv2_config_abz_uvw_signal_edge>
800052f4:	a835                	j	80005330 <.L34>

800052f6 <.L35>:
    } else if (config->work_mode == qeiv2_work_mode_ud) {
800052f6:	47a2                	lw	a5,8(sp)
800052f8:	0007c703          	lbu	a4,0(a5)
800052fc:	4789                	li	a5,2
800052fe:	00f71b63          	bne	a4,a5,80005314 <.L36>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
80005302:	4785                	li	a5,1
80005304:	4705                	li	a4,1
80005306:	4681                	li	a3,0
80005308:	4605                	li	a2,1
8000530a:	4585                	li	a1,1
8000530c:	4532                	lw	a0,12(sp)
8000530e:	345030ef          	jal	80008e52 <qeiv2_config_abz_uvw_signal_edge>
80005312:	a839                	j	80005330 <.L34>

80005314 <.L36>:
    } else if (config->work_mode == qeiv2_work_mode_uvw) {
80005314:	47a2                	lw	a5,8(sp)
80005316:	0007c703          	lbu	a4,0(a5)
8000531a:	478d                	li	a5,3
8000531c:	00f71a63          	bne	a4,a5,80005330 <.L34>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, true, true, true);
80005320:	4785                	li	a5,1
80005322:	4705                	li	a4,1
80005324:	4685                	li	a3,1
80005326:	4605                	li	a2,1
80005328:	4585                	li	a1,1
8000532a:	4532                	lw	a0,12(sp)
8000532c:	327030ef          	jal	80008e52 <qeiv2_config_abz_uvw_signal_edge>

80005330 <.L34>:
    } else {
        ;
    }
    qeiv2_release_counter(qeiv2_x);
80005330:	4532                	lw	a0,12(sp)
80005332:	3de5                	jal	8000522a <qeiv2_release_counter>
}
80005334:	0001                	nop
80005336:	40f2                	lw	ra,28(sp)
80005338:	6105                	addi	sp,sp,32
8000533a:	8082                	ret

Disassembly of section .text.qeiv2_config_filter:

8000533c <qeiv2_config_filter>:

    return status_success;
}

void qeiv2_config_filter(QEIV2_Type *qeiv2_x, qeiv2_filter_phase_t phase, bool outinv, qeiv2_filter_mode_t mode, bool sync, uint32_t filtlen)
{
8000533c:	1101                	addi	sp,sp,-32
8000533e:	c62a                	sw	a0,12(sp)
80005340:	c23e                	sw	a5,4(sp)
80005342:	87ae                	mv	a5,a1
80005344:	00f105a3          	sb	a5,11(sp)
80005348:	87b2                	mv	a5,a2
8000534a:	00f10523          	sb	a5,10(sp)
8000534e:	87b6                	mv	a5,a3
80005350:	00f104a3          	sb	a5,9(sp)
80005354:	87ba                	mv	a5,a4
80005356:	00f10423          	sb	a5,8(sp)
    uint32_t len = filtlen;
8000535a:	4792                	lw	a5,4(sp)
8000535c:	ce3e                	sw	a5,28(sp)
    uint8_t shift;
    for (shift = 0; shift <= 7u; shift++) {
8000535e:	00010da3          	sb	zero,27(sp)
80005362:	a00d                	j	80005384 <.L81>

80005364 <.L85>:
        if (shift > 0) {
80005364:	01b14783          	lbu	a5,27(sp)
80005368:	c781                	beqz	a5,80005370 <.L82>
            len >>= 1u;
8000536a:	47f2                	lw	a5,28(sp)
8000536c:	8385                	srli	a5,a5,0x1
8000536e:	ce3e                	sw	a5,28(sp)

80005370 <.L82>:
        }
        if (len <= 0x1FFu) {
80005370:	4772                	lw	a4,28(sp)
80005372:	1ff00793          	li	a5,511
80005376:	00e7fd63          	bgeu	a5,a4,80005390 <.L87>
    for (shift = 0; shift <= 7u; shift++) {
8000537a:	01b14783          	lbu	a5,27(sp)
8000537e:	0785                	addi	a5,a5,1
80005380:	00f10da3          	sb	a5,27(sp)

80005384 <.L81>:
80005384:	01b14703          	lbu	a4,27(sp)
80005388:	479d                	li	a5,7
8000538a:	fce7fde3          	bgeu	a5,a4,80005364 <.L85>
8000538e:	a011                	j	80005392 <.L84>

80005390 <.L87>:
            break;
80005390:	0001                	nop

80005392 <.L84>:
        }
    }
    if (len > 0x1FFu) {
80005392:	4772                	lw	a4,28(sp)
80005394:	1ff00793          	li	a5,511
80005398:	00e7f863          	bgeu	a5,a4,800053a8 <.L86>
        len = 0x1FFu;
8000539c:	1ff00793          	li	a5,511
800053a0:	ce3e                	sw	a5,28(sp)
        shift = 7u;
800053a2:	479d                	li	a5,7
800053a4:	00f10da3          	sb	a5,27(sp)

800053a8 <.L86>:
    }

    qeiv2_x->FILT_CFG[phase] =
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
800053a8:	00a14783          	lbu	a5,10(sp)
800053ac:	01079713          	slli	a4,a5,0x10
800053b0:	67c1                	lui	a5,0x10
800053b2:	8f7d                	and	a4,a4,a5
800053b4:	00914783          	lbu	a5,9(sp)
800053b8:	07b6                	slli	a5,a5,0xd
800053ba:	0807c7b3          	zext.h	a5,a5
800053be:	8f5d                	or	a4,a4,a5
800053c0:	00814783          	lbu	a5,8(sp)
800053c4:	00c79693          	slli	a3,a5,0xc
800053c8:	6785                	lui	a5,0x1
800053ca:	8ff5                	and	a5,a5,a3
800053cc:	00f766b3          	or	a3,a4,a5
800053d0:	01b14783          	lbu	a5,27(sp)
800053d4:	00979713          	slli	a4,a5,0x9
800053d8:	47f2                	lw	a5,28(sp)
800053da:	8f5d                	or	a4,a4,a5
800053dc:	6785                	lui	a5,0x1
800053de:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
800053e0:	8f7d                	and	a4,a4,a5
    qeiv2_x->FILT_CFG[phase] =
800053e2:	00b14783          	lbu	a5,11(sp)
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
800053e6:	8f55                	or	a4,a4,a3
    qeiv2_x->FILT_CFG[phase] =
800053e8:	46b2                	lw	a3,12(sp)
800053ea:	02478793          	addi	a5,a5,36
800053ee:	078a                	slli	a5,a5,0x2
800053f0:	97b6                	add	a5,a5,a3
800053f2:	c398                	sw	a4,0(a5)
}
800053f4:	0001                	nop
800053f6:	6105                	addi	sp,sp,32
800053f8:	8082                	ret

Disassembly of section .text.hpm_mcl_abz_get_theta:

800053fa <hpm_mcl_abz_get_theta>:
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
#include "hpm_qeiv2_drv.h"
#endif

hpm_mcl_stat_t hpm_mcl_abz_get_theta(void *qei_base, uint32_t phase_count, float deta_theta, float *theta)
{
800053fa:	7179                	addi	sp,sp,-48
800053fc:	d606                	sw	ra,44(sp)
800053fe:	c62a                	sw	a0,12(sp)
80005400:	c42e                	sw	a1,8(sp)
80005402:	e22a                	fsw	fa0,4(sp)
80005404:	c032                	sw	a2,0(sp)
    uint32_t  pos;
    float angle = 0.0;
80005406:	ce02                	sw	zero,28(sp)

    MCL_ASSERT_OPT(theta != NULL, mcl_invalid_pointer);
80005408:	4782                	lw	a5,0(sp)
8000540a:	eb91                	bnez	a5,8000541e <.L6>
8000540c:	46d1                	li	a3,20
8000540e:	a7418613          	addi	a2,gp,-1420 # 8000330c <.LC0>
80005412:	458d                	li	a1,3
80005414:	ac018513          	addi	a0,gp,-1344 # 80003358 <.LC1>
80005418:	2f3d                	jal	80005b56 <printf>
8000541a:	478d                	li	a5,3
8000541c:	a02d                	j	80005446 <.L7>

8000541e <.L6>:
#ifdef HPMSOC_HAS_HPMSDK_QEI
    pos = qei_get_current_phase_phcnt((QEI_Type *)qei_base);
#endif
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
    pos = qeiv2_get_current_phase_phcnt((QEIV2_Type *)qei_base);
8000541e:	4532                	lw	a0,12(sp)
80005420:	3e7030ef          	jal	80009006 <qeiv2_get_current_phase_phcnt>
80005424:	cc2a                	sw	a0,24(sp)
#endif
    angle = pos % phase_count;
80005426:	4762                	lw	a4,24(sp)
80005428:	47a2                	lw	a5,8(sp)
8000542a:	02f777b3          	remu	a5,a4,a5
8000542e:	d017f7d3          	fcvt.s.wu	fa5,a5
80005432:	ee3e                	fsw	fa5,28(sp)
    angle *= deta_theta;
80005434:	6772                	flw	fa4,28(sp)
80005436:	6792                	flw	fa5,4(sp)
80005438:	10f777d3          	fmul.s	fa5,fa4,fa5
8000543c:	ee3e                	fsw	fa5,28(sp)
    *theta = angle;
8000543e:	4782                	lw	a5,0(sp)
80005440:	67f2                	flw	fa5,28(sp)
80005442:	e39c                	fsw	fa5,0(a5)

    return mcl_success;
80005444:	4781                	li	a5,0

80005446 <.L7>:
}
80005446:	853e                	mv	a0,a5
80005448:	50b2                	lw	ra,44(sp)
8000544a:	6145                	addi	sp,sp,48
8000544c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_xtoa:

8000544e <__SEGGER_RTL_xtoa>:
8000544e:	882e                	mv	a6,a1
80005450:	ca91                	beqz	a3,80005464 <__SEGGER_RTL_xtoa+0x16>
80005452:	00180693          	addi	a3,a6,1
80005456:	02d00593          	li	a1,45
8000545a:	00b80023          	sb	a1,0(a6)
8000545e:	40a00533          	neg	a0,a0
80005462:	a011                	j	80005466 <__SEGGER_RTL_xtoa+0x18>
80005464:	86c2                	mv	a3,a6
80005466:	ffe68713          	addi	a4,a3,-2 # f3fffffe <__AHB_SRAM_segment_end__+0x3df7ffe>
8000546a:	48a5                	li	a7,9
8000546c:	85aa                	mv	a1,a0
8000546e:	02c55533          	divu	a0,a0,a2
80005472:	02c507b3          	mul	a5,a0,a2
80005476:	40f587b3          	sub	a5,a1,a5
8000547a:	00f8e563          	bltu	a7,a5,80005484 <__SEGGER_RTL_xtoa+0x36>
8000547e:	03078793          	addi	a5,a5,48
80005482:	a019                	j	80005488 <__SEGGER_RTL_xtoa+0x3a>
80005484:	05778793          	addi	a5,a5,87
80005488:	00f70123          	sb	a5,2(a4) # 80000002 <_extram_size+0x7e000002>
8000548c:	0705                	addi	a4,a4,1
8000548e:	fcc5ffe3          	bgeu	a1,a2,8000546c <__SEGGER_RTL_xtoa+0x1e>
80005492:	00070123          	sb	zero,2(a4)
80005496:	0006c503          	lbu	a0,0(a3)
8000549a:	85ba                	mv	a1,a4
8000549c:	00174603          	lbu	a2,1(a4)
800054a0:	00a700a3          	sb	a0,1(a4)
800054a4:	00168513          	addi	a0,a3,1
800054a8:	00c68023          	sb	a2,0(a3)
800054ac:	177d                	addi	a4,a4,-1
800054ae:	86aa                	mv	a3,a0
800054b0:	feb563e3          	bltu	a0,a1,80005496 <__SEGGER_RTL_xtoa+0x48>
800054b4:	8542                	mv	a0,a6
800054b6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_X_assert:

800054b8 <__SEGGER_RTL_X_assert>:
800054b8:	1101                	addi	sp,sp,-32
800054ba:	ce06                	sw	ra,28(sp)
800054bc:	cc22                	sw	s0,24(sp)
800054be:	ca26                	sw	s1,20(sp)
800054c0:	86b2                	mv	a3,a2
800054c2:	842e                	mv	s0,a1
800054c4:	84aa                	mv	s1,a0
800054c6:	004c                	addi	a1,sp,4
800054c8:	4629                	li	a2,10
800054ca:	8536                	mv	a0,a3
800054cc:	3ad030ef          	jal	80009078 <itoa>
800054d0:	8522                	mv	a0,s0
800054d2:	435030ef          	jal	80009106 <__SEGGER_RTL_puts_no_nl>
800054d6:	8000a537          	lui	a0,0x8000a
800054da:	dff50513          	addi	a0,a0,-513 # 80009dff <.L.str>
800054de:	429030ef          	jal	80009106 <__SEGGER_RTL_puts_no_nl>
800054e2:	0048                	addi	a0,sp,4
800054e4:	423030ef          	jal	80009106 <__SEGGER_RTL_puts_no_nl>
800054e8:	0eb18513          	addi	a0,gp,235 # 80003983 <.L.str.1>
800054ec:	41b030ef          	jal	80009106 <__SEGGER_RTL_puts_no_nl>
800054f0:	8526                	mv	a0,s1
800054f2:	415030ef          	jal	80009106 <__SEGGER_RTL_puts_no_nl>
800054f6:	8000a537          	lui	a0,0x8000a
800054fa:	e0150513          	addi	a0,a0,-511 # 80009e01 <.L.str.2>
800054fe:	409030ef          	jal	80009106 <__SEGGER_RTL_puts_no_nl>
80005502:	3a3030ef          	jal	800090a4 <abort>

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_DFL:

80005506 <__SEGGER_RTL_SIGNAL_SIG_DFL>:
80005506:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_ERR:

80005508 <__SEGGER_RTL_SIGNAL_SIG_ERR>:
80005508:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_IGN:

8000550a <__SEGGER_RTL_SIGNAL_SIG_IGN>:
8000550a:	8082                	ret

Disassembly of section .text.libc.__floatundisf:

8000550c <__floatundisf>:
8000550c:	e581                	bnez	a1,80005514 <.L__floatundisf_big>
8000550e:	d0157553          	fcvt.s.wu	fa0,a0
80005512:	8082                	ret

80005514 <.L__floatundisf_big>:
80005514:	c9ad                	beqz	a1,80005586 <.L__floatundisf_high_word_zero>
80005516:	4701                	li	a4,0
80005518:	0105d693          	srli	a3,a1,0x10
8000551c:	e299                	bnez	a3,80005522 <.Ltmp30>
8000551e:	0741                	addi	a4,a4,16
80005520:	05c2                	slli	a1,a1,0x10

80005522 <.Ltmp30>:
80005522:	0185d693          	srli	a3,a1,0x18
80005526:	e299                	bnez	a3,8000552c <.Ltmp31>
80005528:	0721                	addi	a4,a4,8
8000552a:	05a2                	slli	a1,a1,0x8

8000552c <.Ltmp31>:
8000552c:	01c5d693          	srli	a3,a1,0x1c
80005530:	e299                	bnez	a3,80005536 <.Ltmp32>
80005532:	0711                	addi	a4,a4,4
80005534:	0592                	slli	a1,a1,0x4

80005536 <.Ltmp32>:
80005536:	01e5d693          	srli	a3,a1,0x1e
8000553a:	e299                	bnez	a3,80005540 <.Ltmp33>
8000553c:	0709                	addi	a4,a4,2
8000553e:	058a                	slli	a1,a1,0x2

80005540 <.Ltmp33>:
80005540:	0005c463          	bltz	a1,80005548 <.Ltmp34>
80005544:	0705                	addi	a4,a4,1
80005546:	0586                	slli	a1,a1,0x1

80005548 <.Ltmp34>:
80005548:	fff74613          	not	a2,a4
8000554c:	00c556b3          	srl	a3,a0,a2
80005550:	8285                	srli	a3,a3,0x1
80005552:	8dd5                	or	a1,a1,a3
80005554:	00e51533          	sll	a0,a0,a4
80005558:	0be60613          	addi	a2,a2,190
8000555c:	00a03533          	snez	a0,a0
80005560:	8dc9                	or	a1,a1,a0

80005562 <.L__floatundisf_round_and_pack>:
80005562:	065e                	slli	a2,a2,0x17
80005564:	0085d513          	srli	a0,a1,0x8
80005568:	05de                	slli	a1,a1,0x17
8000556a:	0005a333          	sltz	t1,a1
8000556e:	95ae                	add	a1,a1,a1
80005570:	959a                	add	a1,a1,t1
80005572:	0005d663          	bgez	a1,8000557e <.L__floatundisf_round_down>
80005576:	95ae                	add	a1,a1,a1
80005578:	00b035b3          	snez	a1,a1
8000557c:	952e                	add	a0,a0,a1

8000557e <.L__floatundisf_round_down>:
8000557e:	9532                	add	a0,a0,a2

80005580 <.L__floatundisf_done>:
80005580:	f0050553          	fmv.w.x	fa0,a0
80005584:	8082                	ret

80005586 <.L__floatundisf_high_word_zero>:
80005586:	dd6d                	beqz	a0,80005580 <.L__floatundisf_done>
80005588:	09d00613          	li	a2,157
8000558c:	01055693          	srli	a3,a0,0x10
80005590:	e299                	bnez	a3,80005596 <.Ltmp35>
80005592:	0542                	slli	a0,a0,0x10
80005594:	1641                	addi	a2,a2,-16

80005596 <.Ltmp35>:
80005596:	01855693          	srli	a3,a0,0x18
8000559a:	e299                	bnez	a3,800055a0 <.Ltmp36>
8000559c:	0522                	slli	a0,a0,0x8
8000559e:	1661                	addi	a2,a2,-8

800055a0 <.Ltmp36>:
800055a0:	01c55693          	srli	a3,a0,0x1c
800055a4:	e299                	bnez	a3,800055aa <.Ltmp37>
800055a6:	0512                	slli	a0,a0,0x4
800055a8:	1671                	addi	a2,a2,-4

800055aa <.Ltmp37>:
800055aa:	01e55693          	srli	a3,a0,0x1e
800055ae:	e299                	bnez	a3,800055b4 <.Ltmp38>
800055b0:	050a                	slli	a0,a0,0x2
800055b2:	1679                	addi	a2,a2,-2

800055b4 <.Ltmp38>:
800055b4:	00054463          	bltz	a0,800055bc <.Ltmp39>
800055b8:	0506                	slli	a0,a0,0x1
800055ba:	167d                	addi	a2,a2,-1

800055bc <.Ltmp39>:
800055bc:	85aa                	mv	a1,a0
800055be:	4501                	li	a0,0
800055c0:	b74d                	j	80005562 <.L__floatundisf_round_and_pack>

Disassembly of section .text.libc.__extendsfdf2:

800055c2 <__extendsfdf2>:
800055c2:	e0050553          	fmv.x.w	a0,fa0
800055c6:	00151293          	slli	t0,a0,0x1
800055ca:	010006b7          	lui	a3,0x1000
800055ce:	02d2ea63          	bltu	t0,a3,80005602 <.L__extendsfdf2_subnormal>
800055d2:	0042d593          	srli	a1,t0,0x4
800055d6:	38000637          	lui	a2,0x38000
800055da:	95b2                	add	a1,a1,a2
800055dc:	01f55693          	srli	a3,a0,0x1f
800055e0:	06fe                	slli	a3,a3,0x1f
800055e2:	8dd5                	or	a1,a1,a3
800055e4:	0576                	slli	a0,a0,0x1d
800055e6:	ff0006b7          	lui	a3,0xff000
800055ea:	00d2f363          	bgeu	t0,a3,800055f0 <.L__extendsfdf2_inf_nan>
800055ee:	8082                	ret

800055f0 <.L__extendsfdf2_inf_nan>:
800055f0:	38000637          	lui	a2,0x38000
800055f4:	95b2                	add	a1,a1,a2
800055f6:	00d28563          	beq	t0,a3,80005600 <.L__extendsfdf2_ret>
800055fa:	00080637          	lui	a2,0x80
800055fe:	8dd1                	or	a1,a1,a2

80005600 <.L__extendsfdf2_ret>:
80005600:	8082                	ret

80005602 <.L__extendsfdf2_subnormal>:
80005602:	01f55593          	srli	a1,a0,0x1f
80005606:	05fe                	slli	a1,a1,0x1f
80005608:	4501                	li	a0,0
8000560a:	8082                	ret

Disassembly of section .text.libc.__truncdfsf2:

8000560c <__truncdfsf2>:
8000560c:	00159693          	slli	a3,a1,0x1
80005610:	82d5                	srli	a3,a3,0x15
80005612:	7ff00613          	li	a2,2047
80005616:	04c68a63          	beq	a3,a2,8000566a <.L__truncdfsf2_inf_nan>
8000561a:	c8068693          	addi	a3,a3,-896 # fefffc80 <__AHB_SRAM_segment_end__+0xedf7c80>
8000561e:	04d05063          	blez	a3,8000565e <.L__truncdfsf2_underflow>
80005622:	0ff00613          	li	a2,255
80005626:	04c6f663          	bgeu	a3,a2,80005672 <.L__truncdfsf2_inf>
8000562a:	06de                	slli	a3,a3,0x17
8000562c:	01f5d613          	srli	a2,a1,0x1f
80005630:	067e                	slli	a2,a2,0x1f
80005632:	8ed1                	or	a3,a3,a2
80005634:	05b2                	slli	a1,a1,0xc
80005636:	01455613          	srli	a2,a0,0x14
8000563a:	8dd1                	or	a1,a1,a2
8000563c:	81a5                	srli	a1,a1,0x9
8000563e:	00251613          	slli	a2,a0,0x2
80005642:	00062733          	sltz	a4,a2
80005646:	9632                	add	a2,a2,a2
80005648:	000627b3          	sltz	a5,a2
8000564c:	9632                	add	a2,a2,a2
8000564e:	963a                	add	a2,a2,a4
80005650:	c211                	beqz	a2,80005654 <.L__truncdfsf2_no_round_tie>
80005652:	95be                	add	a1,a1,a5

80005654 <.L__truncdfsf2_no_round_tie>:
80005654:	00d58533          	add	a0,a1,a3
80005658:	f0050553          	fmv.w.x	fa0,a0
8000565c:	8082                	ret

8000565e <.L__truncdfsf2_underflow>:
8000565e:	01f5d513          	srli	a0,a1,0x1f
80005662:	057e                	slli	a0,a0,0x1f
80005664:	f0050553          	fmv.w.x	fa0,a0
80005668:	8082                	ret

8000566a <.L__truncdfsf2_inf_nan>:
8000566a:	00c59693          	slli	a3,a1,0xc
8000566e:	8ec9                	or	a3,a3,a0
80005670:	ea91                	bnez	a3,80005684 <.L__truncdfsf2_nan>

80005672 <.L__truncdfsf2_inf>:
80005672:	81fd                	srli	a1,a1,0x1f
80005674:	05fe                	slli	a1,a1,0x1f
80005676:	7f800537          	lui	a0,0x7f800
8000567a:	8d4d                	or	a0,a0,a1
8000567c:	4581                	li	a1,0
8000567e:	f0050553          	fmv.w.x	fa0,a0
80005682:	8082                	ret

80005684 <.L__truncdfsf2_nan>:
80005684:	800006b7          	lui	a3,0x80000
80005688:	00d5f633          	and	a2,a1,a3
8000568c:	058e                	slli	a1,a1,0x3
8000568e:	8175                	srli	a0,a0,0x1d
80005690:	8d4d                	or	a0,a0,a1
80005692:	0506                	slli	a0,a0,0x1
80005694:	8105                	srli	a0,a0,0x1
80005696:	8d51                	or	a0,a0,a2
80005698:	82a5                	srli	a3,a3,0x9
8000569a:	8d55                	or	a0,a0,a3
8000569c:	f0050553          	fmv.w.x	fa0,a0
800056a0:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnan:

800056a2 <__SEGGER_RTL_float32_isnan>:
800056a2:	e0051553          	fclass.s	a0,fa0
800056a6:	30057513          	andi	a0,a0,768
800056aa:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isinf:

800056ac <__SEGGER_RTL_float32_isinf>:
800056ac:	e0051553          	fclass.s	a0,fa0
800056b0:	08157513          	andi	a0,a0,129
800056b4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnormal:

800056b6 <__SEGGER_RTL_float32_isnormal>:
800056b6:	e0051553          	fclass.s	a0,fa0
800056ba:	04257513          	andi	a0,a0,66
800056be:	8082                	ret

Disassembly of section .text.libc.frexpf:

800056c0 <frexpf>:
800056c0:	e00505d3          	fmv.x.w	a1,fa0
800056c4:	0175d613          	srli	a2,a1,0x17
800056c8:	0ff67613          	zext.b	a2,a2
800056cc:	0ff00693          	li	a3,255
800056d0:	00d60363          	beq	a2,a3,800056d6 <frexpf+0x16>
800056d4:	e601                	bnez	a2,800056dc <frexpf+0x1c>
800056d6:	00052023          	sw	zero,0(a0) # 7f800000 <_extram_size+0x7d800000>
800056da:	8082                	ret
800056dc:	f8260613          	addi	a2,a2,-126 # 7ff82 <__DLM_segment_size__+0x3ff82>
800056e0:	c110                	sw	a2,0(a0)
800056e2:	80800537          	lui	a0,0x80800
800056e6:	157d                	addi	a0,a0,-1 # 807fffff <__FLASH_segment_used_end__+0x7f5a13>
800056e8:	8d6d                	and	a0,a0,a1
800056ea:	3f0005b7          	lui	a1,0x3f000
800056ee:	8d4d                	or	a0,a0,a1
800056f0:	f0050553          	fmv.w.x	fa0,a0
800056f4:	8082                	ret

Disassembly of section .text.libc.fmodf:

800056f6 <fmodf>:
800056f6:	e0051553          	fclass.s	a0,fa0
800056fa:	3bf57593          	andi	a1,a0,959
800056fe:	e1e5                	bnez	a1,800057de <fmodf+0xe8>
80005700:	e00595d3          	fclass.s	a1,fa1
80005704:	3bf5f593          	andi	a1,a1,959
80005708:	e9f9                	bnez	a1,800057de <fmodf+0xe8>
8000570a:	e0058653          	fmv.x.w	a2,fa1
8000570e:	e0050753          	fmv.x.w	a4,fa0
80005712:	80000537          	lui	a0,0x80000
80005716:	00171593          	slli	a1,a4,0x1
8000571a:	0015d693          	srli	a3,a1,0x1
8000571e:	00a77833          	and	a6,a4,a0
80005722:	0cd67963          	bgeu	a2,a3,800057f4 <fmodf+0xfe>
80005726:	008007b7          	lui	a5,0x800
8000572a:	81e1                	srli	a1,a1,0x18
8000572c:	fff78513          	addi	a0,a5,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005730:	c589                	beqz	a1,8000573a <fmodf+0x44>
80005732:	00a776b3          	and	a3,a4,a0
80005736:	8edd                	or	a3,a3,a5
80005738:	a831                	j	80005754 <fmodf+0x5e>
8000573a:	0176d593          	srli	a1,a3,0x17
8000573e:	e991                	bnez	a1,80005752 <fmodf+0x5c>
80005740:	8736                	mv	a4,a3
80005742:	00171693          	slli	a3,a4,0x1
80005746:	01675793          	srli	a5,a4,0x16
8000574a:	15fd                	addi	a1,a1,-1 # 3effffff <_extram_size+0x3cffffff>
8000574c:	8736                	mv	a4,a3
8000574e:	dbf5                	beqz	a5,80005742 <fmodf+0x4c>
80005750:	a011                	j	80005754 <fmodf+0x5e>
80005752:	4581                	li	a1,0
80005754:	00161713          	slli	a4,a2,0x1
80005758:	8361                	srli	a4,a4,0x18
8000575a:	c711                	beqz	a4,80005766 <fmodf+0x70>
8000575c:	8d71                	and	a0,a0,a2
8000575e:	00800637          	lui	a2,0x800
80005762:	8e49                	or	a2,a2,a0
80005764:	a829                	j	8000577e <fmodf+0x88>
80005766:	4701                	li	a4,0
80005768:	01765513          	srli	a0,a2,0x17
8000576c:	e909                	bnez	a0,8000577e <fmodf+0x88>
8000576e:	87b2                	mv	a5,a2
80005770:	00179613          	slli	a2,a5,0x1
80005774:	0167d513          	srli	a0,a5,0x16
80005778:	177d                	addi	a4,a4,-1
8000577a:	87b2                	mv	a5,a2
8000577c:	d975                	beqz	a0,80005770 <fmodf+0x7a>
8000577e:	02b75063          	bge	a4,a1,8000579e <fmodf+0xa8>
80005782:	40c687b3          	sub	a5,a3,a2
80005786:	0007c563          	bltz	a5,80005790 <fmodf+0x9a>
8000578a:	02c68063          	beq	a3,a2,800057aa <fmodf+0xb4>
8000578e:	a011                	j	80005792 <fmodf+0x9c>
80005790:	87b6                	mv	a5,a3
80005792:	15fd                	addi	a1,a1,-1
80005794:	00179693          	slli	a3,a5,0x1
80005798:	feb745e3          	blt	a4,a1,80005782 <fmodf+0x8c>
8000579c:	85ba                	mv	a1,a4
8000579e:	40c68733          	sub	a4,a3,a2
800057a2:	00074763          	bltz	a4,800057b0 <fmodf+0xba>
800057a6:	00c69663          	bne	a3,a2,800057b2 <fmodf+0xbc>
800057aa:	f0080553          	fmv.w.x	fa0,a6
800057ae:	8082                	ret
800057b0:	8736                	mv	a4,a3
800057b2:	01775513          	srli	a0,a4,0x17
800057b6:	e909                	bnez	a0,800057c8 <fmodf+0xd2>
800057b8:	00171613          	slli	a2,a4,0x1
800057bc:	01675513          	srli	a0,a4,0x16
800057c0:	15fd                	addi	a1,a1,-1
800057c2:	8732                	mv	a4,a2
800057c4:	d975                	beqz	a0,800057b8 <fmodf+0xc2>
800057c6:	a011                	j	800057ca <fmodf+0xd4>
800057c8:	863a                	mv	a2,a4
800057ca:	02b05863          	blez	a1,800057fa <fmodf+0x104>
800057ce:	fff58693          	addi	a3,a1,-1
800057d2:	06de                	slli	a3,a3,0x17
800057d4:	96c2                	add	a3,a3,a6
800057d6:	9636                	add	a2,a2,a3
800057d8:	f0060553          	fmv.w.x	fa0,a2
800057dc:	8082                	ret
800057de:	30057593          	andi	a1,a0,768
800057e2:	fded                	bnez	a1,800057dc <fmodf+0xe6>
800057e4:	e00595d3          	fclass.s	a1,fa1
800057e8:	3005f613          	andi	a2,a1,768
800057ec:	ce09                	beqz	a2,80005806 <fmodf+0x110>
800057ee:	20b58553          	fmv.s	fa0,fa1
800057f2:	8082                	ret
800057f4:	fad60be3          	beq	a2,a3,800057aa <fmodf+0xb4>
800057f8:	b7d5                	j	800057dc <fmodf+0xe6>
800057fa:	4681                	li	a3,0
800057fc:	4505                	li	a0,1
800057fe:	8d0d                	sub	a0,a0,a1
80005800:	00a65633          	srl	a2,a2,a0
80005804:	b7f9                	j	800057d2 <fmodf+0xdc>
80005806:	f00007d3          	fmv.w.x	fa5,zero
8000580a:	a0f52653          	feq.s	a2,fa0,fa5
8000580e:	c601                	beqz	a2,80005816 <fmodf+0x120>
80005810:	a0f5a653          	feq.s	a2,fa1,fa5
80005814:	d661                	beqz	a2,800057dc <fmodf+0xe6>
80005816:	08157513          	andi	a0,a0,129
8000581a:	c511                	beqz	a0,80005826 <fmodf+0x130>
8000581c:	7fc00537          	lui	a0,0x7fc00
80005820:	f0050553          	fmv.w.x	fa0,a0
80005824:	8082                	ret
80005826:	0815f513          	andi	a0,a1,129
8000582a:	f94d                	bnez	a0,800057dc <fmodf+0xe6>
8000582c:	e0058553          	fmv.x.w	a0,fa1
80005830:	0506                	slli	a0,a0,0x1
80005832:	00155613          	srli	a2,a0,0x1
80005836:	ec061ce3          	bnez	a2,8000570e <fmodf+0x18>
8000583a:	b7cd                	j	8000581c <fmodf+0x126>

Disassembly of section .text.libc.abs:

8000583c <abs>:
8000583c:	41f55593          	srai	a1,a0,0x1f
80005840:	8d2d                	xor	a0,a0,a1
80005842:	8d0d                	sub	a0,a0,a1
80005844:	8082                	ret

Disassembly of section .text.libc.memcpy:

80005846 <memcpy>:
80005846:	c251                	beqz	a2,800058ca <.Lmemcpy_done>
80005848:	87aa                	mv	a5,a0
8000584a:	00b546b3          	xor	a3,a0,a1
8000584e:	06fa                	slli	a3,a3,0x1e
80005850:	e2bd                	bnez	a3,800058b6 <.Lmemcpy_byte_copy>
80005852:	01e51693          	slli	a3,a0,0x1e
80005856:	ce81                	beqz	a3,8000586e <.Lmemcpy_aligned>

80005858 <.Lmemcpy_word_align>:
80005858:	00058683          	lb	a3,0(a1)
8000585c:	00d50023          	sb	a3,0(a0) # 7fc00000 <_extram_size+0x7dc00000>
80005860:	0585                	addi	a1,a1,1
80005862:	0505                	addi	a0,a0,1
80005864:	167d                	addi	a2,a2,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005866:	c22d                	beqz	a2,800058c8 <.Lmemcpy_memcpy_end>
80005868:	01e51693          	slli	a3,a0,0x1e
8000586c:	f6f5                	bnez	a3,80005858 <.Lmemcpy_word_align>

8000586e <.Lmemcpy_aligned>:
8000586e:	02000693          	li	a3,32
80005872:	02d66763          	bltu	a2,a3,800058a0 <.Lmemcpy_word_copy>

80005876 <.Lmemcpy_aligned_block_copy_loop>:
80005876:	4198                	lw	a4,0(a1)
80005878:	c118                	sw	a4,0(a0)
8000587a:	41d8                	lw	a4,4(a1)
8000587c:	c158                	sw	a4,4(a0)
8000587e:	4598                	lw	a4,8(a1)
80005880:	c518                	sw	a4,8(a0)
80005882:	45d8                	lw	a4,12(a1)
80005884:	c558                	sw	a4,12(a0)
80005886:	4998                	lw	a4,16(a1)
80005888:	c918                	sw	a4,16(a0)
8000588a:	49d8                	lw	a4,20(a1)
8000588c:	c958                	sw	a4,20(a0)
8000588e:	4d98                	lw	a4,24(a1)
80005890:	cd18                	sw	a4,24(a0)
80005892:	4dd8                	lw	a4,28(a1)
80005894:	cd58                	sw	a4,28(a0)
80005896:	9536                	add	a0,a0,a3
80005898:	95b6                	add	a1,a1,a3
8000589a:	8e15                	sub	a2,a2,a3
8000589c:	fcd67de3          	bgeu	a2,a3,80005876 <.Lmemcpy_aligned_block_copy_loop>

800058a0 <.Lmemcpy_word_copy>:
800058a0:	c605                	beqz	a2,800058c8 <.Lmemcpy_memcpy_end>
800058a2:	4691                	li	a3,4
800058a4:	00d66963          	bltu	a2,a3,800058b6 <.Lmemcpy_byte_copy>

800058a8 <.Lmemcpy_word_copy_loop>:
800058a8:	4198                	lw	a4,0(a1)
800058aa:	c118                	sw	a4,0(a0)
800058ac:	9536                	add	a0,a0,a3
800058ae:	95b6                	add	a1,a1,a3
800058b0:	8e15                	sub	a2,a2,a3
800058b2:	fed67be3          	bgeu	a2,a3,800058a8 <.Lmemcpy_word_copy_loop>

800058b6 <.Lmemcpy_byte_copy>:
800058b6:	ca09                	beqz	a2,800058c8 <.Lmemcpy_memcpy_end>

800058b8 <.Lmemcpy_byte_copy_loop>:
800058b8:	00058703          	lb	a4,0(a1)
800058bc:	00e50023          	sb	a4,0(a0)
800058c0:	0585                	addi	a1,a1,1
800058c2:	0505                	addi	a0,a0,1
800058c4:	167d                	addi	a2,a2,-1
800058c6:	fa6d                	bnez	a2,800058b8 <.Lmemcpy_byte_copy_loop>

800058c8 <.Lmemcpy_memcpy_end>:
800058c8:	853e                	mv	a0,a5

800058ca <.Lmemcpy_done>:
800058ca:	8082                	ret

Disassembly of section .text.libc.strnlen:

800058cc <strnlen>:
800058cc:	cda9                	beqz	a1,80005926 <strnlen+0x5a>
800058ce:	00054603          	lbu	a2,0(a0)
800058d2:	ca31                	beqz	a2,80005926 <strnlen+0x5a>
800058d4:	ffc57713          	andi	a4,a0,-4
800058d8:	00357613          	andi	a2,a0,3
800058dc:	00351693          	slli	a3,a0,0x3
800058e0:	95b2                	add	a1,a1,a2
800058e2:	4310                	lw	a2,0(a4)
800058e4:	57fd                	li	a5,-1
800058e6:	00d796b3          	sll	a3,a5,a3
800058ea:	fff6c693          	not	a3,a3
800058ee:	4791                	li	a5,4
800058f0:	8ed1                	or	a3,a3,a2
800058f2:	02f5ed63          	bltu	a1,a5,8000592c <strnlen+0x60>
800058f6:	01010637          	lui	a2,0x1010
800058fa:	808087b7          	lui	a5,0x80808
800058fe:	10060893          	addi	a7,a2,256 # 1010100 <_flash_size+0x10100>
80005902:	08078793          	addi	a5,a5,128 # 80808080 <__FLASH_segment_used_end__+0x7fda94>
80005906:	480d                	li	a6,3
80005908:	863a                	mv	a2,a4
8000590a:	40d88733          	sub	a4,a7,a3
8000590e:	8f55                	or	a4,a4,a3
80005910:	8f7d                	and	a4,a4,a5
80005912:	00f71c63          	bne	a4,a5,8000592a <strnlen+0x5e>
80005916:	4254                	lw	a3,4(a2)
80005918:	00460713          	addi	a4,a2,4
8000591c:	15f1                	addi	a1,a1,-4
8000591e:	863a                	mv	a2,a4
80005920:	feb865e3          	bltu	a6,a1,8000590a <strnlen+0x3e>
80005924:	a021                	j	8000592c <strnlen+0x60>
80005926:	4501                	li	a0,0
80005928:	8082                	ret
8000592a:	8732                	mv	a4,a2
8000592c:	0ff6f613          	zext.b	a2,a3
80005930:	c215                	beqz	a2,80005954 <strnlen+0x88>
80005932:	6641                	lui	a2,0x10
80005934:	f0060613          	addi	a2,a2,-256 # ff00 <__AHB_SRAM_segment_size__+0x7f00>
80005938:	8e75                	and	a2,a2,a3
8000593a:	ce01                	beqz	a2,80005952 <strnlen+0x86>
8000593c:	00ff0637          	lui	a2,0xff0
80005940:	8e75                	and	a2,a2,a3
80005942:	c205                	beqz	a2,80005962 <strnlen+0x96>
80005944:	82e1                	srli	a3,a3,0x18
80005946:	00d03633          	snez	a2,a3
8000594a:	060d                	addi	a2,a2,3 # ff0003 <__DLM_segment_end__+0xdb0003>
8000594c:	00b67663          	bgeu	a2,a1,80005958 <strnlen+0x8c>
80005950:	a029                	j	8000595a <strnlen+0x8e>
80005952:	4605                	li	a2,1
80005954:	00b66363          	bltu	a2,a1,8000595a <strnlen+0x8e>
80005958:	862e                	mv	a2,a1
8000595a:	40a70533          	sub	a0,a4,a0
8000595e:	9532                	add	a0,a0,a2
80005960:	8082                	ret
80005962:	4609                	li	a2,2
80005964:	feb67ae3          	bgeu	a2,a1,80005958 <strnlen+0x8c>
80005968:	bfcd                	j	8000595a <strnlen+0x8e>

Disassembly of section .text.libc.__SEGGER_RTL_pow10f:

8000596a <__SEGGER_RTL_pow10f>:
8000596a:	3f8006b7          	lui	a3,0x3f800
8000596e:	f00687d3          	fmv.w.x	fa5,a3
80005972:	20f78553          	fmv.s	fa0,fa5
80005976:	c505                	beqz	a0,8000599e <__SEGGER_RTL_pow10f+0x34>
80005978:	41f55593          	srai	a1,a0,0x1f
8000597c:	00b54633          	xor	a2,a0,a1
80005980:	40b605b3          	sub	a1,a2,a1
80005984:	ae018613          	addi	a2,gp,-1312 # 80003378 <__SEGGER_RTL_aPower2f>
80005988:	f0068553          	fmv.w.x	fa0,a3
8000598c:	0015f693          	andi	a3,a1,1
80005990:	c681                	beqz	a3,80005998 <__SEGGER_RTL_pow10f+0x2e>
80005992:	6218                	flw	fa4,0(a2)
80005994:	10e57553          	fmul.s	fa0,fa0,fa4
80005998:	8185                	srli	a1,a1,0x1
8000599a:	0611                	addi	a2,a2,4
8000599c:	f9e5                	bnez	a1,8000598c <__SEGGER_RTL_pow10f+0x22>
8000599e:	00055463          	bgez	a0,800059a6 <__SEGGER_RTL_pow10f+0x3c>
800059a2:	18a7f553          	fdiv.s	fa0,fa5,fa0
800059a6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_putc:

800059a8 <__SEGGER_RTL_putc>:
800059a8:	1141                	addi	sp,sp,-16
800059aa:	c606                	sw	ra,12(sp)
800059ac:	c422                	sw	s0,8(sp)
800059ae:	842a                	mv	s0,a0
800059b0:	4908                	lw	a0,16(a0)
800059b2:	00b103a3          	sb	a1,7(sp)
800059b6:	c11d                	beqz	a0,800059dc <__SEGGER_RTL_putc+0x34>
800059b8:	4010                	lw	a2,0(s0)
800059ba:	4054                	lw	a3,4(s0)
800059bc:	06d67f63          	bgeu	a2,a3,80005a3a <__SEGGER_RTL_putc+0x92>
800059c0:	4850                	lw	a2,20(s0)
800059c2:	00160693          	addi	a3,a2,1
800059c6:	9532                	add	a0,a0,a2
800059c8:	c854                	sw	a3,20(s0)
800059ca:	00b50023          	sb	a1,0(a0)
800059ce:	4848                	lw	a0,20(s0)
800059d0:	4c0c                	lw	a1,24(s0)
800059d2:	06b51463          	bne	a0,a1,80005a3a <__SEGGER_RTL_putc+0x92>
800059d6:	8522                	mv	a0,s0
800059d8:	2885                	jal	80005a48 <__SEGGER_RTL_prin_flush>
800059da:	a085                	j	80005a3a <__SEGGER_RTL_putc+0x92>
800059dc:	4448                	lw	a0,12(s0)
800059de:	c105                	beqz	a0,800059fe <__SEGGER_RTL_putc+0x56>
800059e0:	4010                	lw	a2,0(s0)
800059e2:	4054                	lw	a3,4(s0)
800059e4:	04d67b63          	bgeu	a2,a3,80005a3a <__SEGGER_RTL_putc+0x92>
800059e8:	00160713          	addi	a4,a2,1
800059ec:	8eb9                	xor	a3,a3,a4
800059ee:	0016b693          	seqz	a3,a3
800059f2:	16fd                	addi	a3,a3,-1 # 3f7fffff <_extram_size+0x3d7fffff>
800059f4:	8df5                	and	a1,a1,a3
800059f6:	9532                	add	a0,a0,a2
800059f8:	00b50023          	sb	a1,0(a0)
800059fc:	a83d                	j	80005a3a <__SEGGER_RTL_putc+0x92>
800059fe:	4408                	lw	a0,8(s0)
80005a00:	c115                	beqz	a0,80005a24 <__SEGGER_RTL_putc+0x7c>
80005a02:	4010                	lw	a2,0(s0)
80005a04:	4054                	lw	a3,4(s0)
80005a06:	02d67a63          	bgeu	a2,a3,80005a3a <__SEGGER_RTL_putc+0x92>
80005a0a:	00160713          	addi	a4,a2,1
80005a0e:	060a                	slli	a2,a2,0x2
80005a10:	8eb9                	xor	a3,a3,a4
80005a12:	0016b693          	seqz	a3,a3
80005a16:	16fd                	addi	a3,a3,-1
80005a18:	8df5                	and	a1,a1,a3
80005a1a:	0ff5f593          	zext.b	a1,a1
80005a1e:	9532                	add	a0,a0,a2
80005a20:	c10c                	sw	a1,0(a0)
80005a22:	a821                	j	80005a3a <__SEGGER_RTL_putc+0x92>
80005a24:	5014                	lw	a3,32(s0)
80005a26:	ca91                	beqz	a3,80005a3a <__SEGGER_RTL_putc+0x92>
80005a28:	4008                	lw	a0,0(s0)
80005a2a:	404c                	lw	a1,4(s0)
80005a2c:	00b57763          	bgeu	a0,a1,80005a3a <__SEGGER_RTL_putc+0x92>
80005a30:	00710593          	addi	a1,sp,7
80005a34:	4605                	li	a2,1
80005a36:	8522                	mv	a0,s0
80005a38:	9682                	jalr	a3
80005a3a:	4008                	lw	a0,0(s0)
80005a3c:	0505                	addi	a0,a0,1
80005a3e:	c008                	sw	a0,0(s0)
80005a40:	40b2                	lw	ra,12(sp)
80005a42:	4422                	lw	s0,8(sp)
80005a44:	0141                	addi	sp,sp,16
80005a46:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_prin_flush:

80005a48 <__SEGGER_RTL_prin_flush>:
80005a48:	4950                	lw	a2,20(a0)
80005a4a:	ce19                	beqz	a2,80005a68 <__SEGGER_RTL_prin_flush+0x20>
80005a4c:	1141                	addi	sp,sp,-16
80005a4e:	c606                	sw	ra,12(sp)
80005a50:	c422                	sw	s0,8(sp)
80005a52:	842a                	mv	s0,a0
80005a54:	5114                	lw	a3,32(a0)
80005a56:	c681                	beqz	a3,80005a5e <__SEGGER_RTL_prin_flush+0x16>
80005a58:	480c                	lw	a1,16(s0)
80005a5a:	8522                	mv	a0,s0
80005a5c:	9682                	jalr	a3
80005a5e:	00042a23          	sw	zero,20(s0)
80005a62:	40b2                	lw	ra,12(sp)
80005a64:	4422                	lw	s0,8(sp)
80005a66:	0141                	addi	sp,sp,16
80005a68:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_print_padding:

80005a6a <__SEGGER_RTL_print_padding>:
80005a6a:	02c05963          	blez	a2,80005a9c <__SEGGER_RTL_print_padding+0x32>
80005a6e:	1101                	addi	sp,sp,-32
80005a70:	ce06                	sw	ra,28(sp)
80005a72:	cc22                	sw	s0,24(sp)
80005a74:	ca26                	sw	s1,20(sp)
80005a76:	c84a                	sw	s2,16(sp)
80005a78:	c64e                	sw	s3,12(sp)
80005a7a:	892e                	mv	s2,a1
80005a7c:	84aa                	mv	s1,a0
80005a7e:	00160413          	addi	s0,a2,1
80005a82:	4985                	li	s3,1
80005a84:	8526                	mv	a0,s1
80005a86:	85ca                	mv	a1,s2
80005a88:	3705                	jal	800059a8 <__SEGGER_RTL_putc>
80005a8a:	147d                	addi	s0,s0,-1
80005a8c:	fe89ece3          	bltu	s3,s0,80005a84 <__SEGGER_RTL_print_padding+0x1a>
80005a90:	40f2                	lw	ra,28(sp)
80005a92:	4462                	lw	s0,24(sp)
80005a94:	44d2                	lw	s1,20(sp)
80005a96:	4942                	lw	s2,16(sp)
80005a98:	49b2                	lw	s3,12(sp)
80005a9a:	6105                	addi	sp,sp,32
80005a9c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_pre_padding:

80005a9e <__SEGGER_RTL_pre_padding>:
80005a9e:	0105f693          	andi	a3,a1,16
80005aa2:	e699                	bnez	a3,80005ab0 <__SEGGER_RTL_pre_padding+0x12>
80005aa4:	2005f593          	andi	a1,a1,512
80005aa8:	c589                	beqz	a1,80005ab2 <__SEGGER_RTL_pre_padding+0x14>
80005aaa:	03000593          	li	a1,48
80005aae:	bf75                	j	80005a6a <__SEGGER_RTL_print_padding>
80005ab0:	8082                	ret
80005ab2:	02000593          	li	a1,32
80005ab6:	bf55                	j	80005a6a <__SEGGER_RTL_print_padding>

Disassembly of section .text.libc.vfprintf:

80005ab8 <vfprintf>:
80005ab8:	1141                	addi	sp,sp,-16
80005aba:	c606                	sw	ra,12(sp)
80005abc:	c422                	sw	s0,8(sp)
80005abe:	c226                	sw	s1,4(sp)
80005ac0:	c04a                	sw	s2,0(sp)
80005ac2:	8932                	mv	s2,a2
80005ac4:	84ae                	mv	s1,a1
80005ac6:	842a                	mv	s0,a0
80005ac8:	216040ef          	jal	80009cde <__SEGGER_RTL_current_locale>
80005acc:	85aa                	mv	a1,a0
80005ace:	8522                	mv	a0,s0
80005ad0:	8626                	mv	a2,s1
80005ad2:	86ca                	mv	a3,s2
80005ad4:	40b2                	lw	ra,12(sp)
80005ad6:	4422                	lw	s0,8(sp)
80005ad8:	4492                	lw	s1,4(sp)
80005ada:	4902                	lw	s2,0(sp)
80005adc:	0141                	addi	sp,sp,16
80005ade:	a009                	j	80005ae0 <vfprintf_l>

Disassembly of section .text.libc.vfprintf_l:

80005ae0 <vfprintf_l>:
80005ae0:	54c032ef          	jal	t0,8000902c <__riscv_save_10>
80005ae4:	7179                	addi	sp,sp,-48
80005ae6:	1080                	addi	s0,sp,96
80005ae8:	8936                	mv	s2,a3
80005aea:	89b2                	mv	s3,a2
80005aec:	8a2e                	mv	s4,a1
80005aee:	8aaa                	mv	s5,a0
80005af0:	4ea030ef          	jal	80008fda <__SEGGER_RTL_X_file_bufsize>
80005af4:	8baa                	mv	s7,a0
80005af6:	8b0a                	mv	s6,sp
80005af8:	053d                	addi	a0,a0,15
80005afa:	9941                	andi	a0,a0,-16
80005afc:	40a104b3          	sub	s1,sp,a0
80005b00:	8126                	mv	sp,s1
80005b02:	fa840513          	addi	a0,s0,-88
80005b06:	02400613          	li	a2,36
80005b0a:	4581                	li	a1,0
80005b0c:	102040ef          	jal	80009c0e <memset>
80005b10:	80000537          	lui	a0,0x80000
80005b14:	800065b7          	lui	a1,0x80006
80005b18:	b4c58593          	addi	a1,a1,-1204 # 80005b4c <__SEGGER_RTL_stream_write>
80005b1c:	157d                	addi	a0,a0,-1 # 7fffffff <_extram_size+0x7dffffff>
80005b1e:	faa42623          	sw	a0,-84(s0)
80005b22:	fa942c23          	sw	s1,-72(s0)
80005b26:	fd742023          	sw	s7,-64(s0)
80005b2a:	fd442223          	sw	s4,-60(s0)
80005b2e:	fcb42423          	sw	a1,-56(s0)
80005b32:	fd542623          	sw	s5,-52(s0)
80005b36:	fa840513          	addi	a0,s0,-88
80005b3a:	85ce                	mv	a1,s3
80005b3c:	864a                	mv	a2,s2
80005b3e:	2091                	jal	80005b82 <__SEGGER_RTL_vfprintf>
80005b40:	815a                	mv	sp,s6
80005b42:	fa040113          	addi	sp,s0,-96
80005b46:	6145                	addi	sp,sp,48
80005b48:	5160306f          	j	8000905e <__riscv_restore_8>

Disassembly of section .text.libc.__SEGGER_RTL_stream_write:

80005b4c <__SEGGER_RTL_stream_write>:
80005b4c:	5154                	lw	a3,36(a0)
80005b4e:	852e                	mv	a0,a1
80005b50:	4585                	li	a1,1
80005b52:	5da0306f          	j	8000912c <fwrite>

Disassembly of section .text.libc.printf:

80005b56 <printf>:
80005b56:	7179                	addi	sp,sp,-48
80005b58:	c606                	sw	ra,12(sp)
80005b5a:	82aa                	mv	t0,a0
80005b5c:	d23e                	sw	a5,36(sp)
80005b5e:	d442                	sw	a6,40(sp)
80005b60:	d646                	sw	a7,44(sp)
80005b62:	01200537          	lui	a0,0x1200
80005b66:	04852503          	lw	a0,72(a0) # 1200048 <stdout>
80005b6a:	ca2e                	sw	a1,20(sp)
80005b6c:	cc32                	sw	a2,24(sp)
80005b6e:	ce36                	sw	a3,28(sp)
80005b70:	d03a                	sw	a4,32(sp)
80005b72:	084c                	addi	a1,sp,20
80005b74:	c42e                	sw	a1,8(sp)
80005b76:	0850                	addi	a2,sp,20
80005b78:	8596                	mv	a1,t0
80005b7a:	3f3d                	jal	80005ab8 <vfprintf>
80005b7c:	40b2                	lw	ra,12(sp)
80005b7e:	6145                	addi	sp,sp,48
80005b80:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_vfprintf_short_float_long:

80005b82 <__SEGGER_RTL_vfprintf>:
80005b82:	4a2032ef          	jal	t0,80009024 <__riscv_save_12>
80005b86:	7119                	addi	sp,sp,-128
80005b88:	fea2                	fsw	fs0,124(sp)
80005b8a:	fca6                	fsw	fs1,120(sp)
80005b8c:	faca                	fsw	fs2,116(sp)
80005b8e:	f8ce                	fsw	fs3,112(sp)
80005b90:	f6d2                	fsw	fs4,108(sp)
80005b92:	f4d6                	fsw	fs5,104(sp)
80005b94:	f2da                	fsw	fs6,100(sp)
80005b96:	f0de                	fsw	fs7,96(sp)
80005b98:	8cae                	mv	s9,a1
80005b9a:	89aa                	mv	s3,a0
80005b9c:	448d                	li	s1,3
80005b9e:	00052023          	sw	zero,0(a0)
80005ba2:	4d41                	li	s10,16
80005ba4:	05e00c13          	li	s8,94
80005ba8:	4929                	li	s2,10
80005baa:	f00009d3          	fmv.w.x	fs3,zero
80005bae:	66666537          	lui	a0,0x66666
80005bb2:	41200437          	lui	s0,0x41200
80005bb6:	3f8006b7          	lui	a3,0x3f800
80005bba:	777d                	lui	a4,0xfffff
80005bbc:	555557b7          	lui	a5,0x55555
80005bc0:	c541aa07          	flw	fs4,-940(gp) # 800034ec <.Lmerged_single>
80005bc4:	f0040453          	fmv.w.x	fs0,s0
80005bc8:	42c805b7          	lui	a1,0x42c80
80005bcc:	f0068ad3          	fmv.w.x	fs5,a3
80005bd0:	51eb86b7          	lui	a3,0x51eb8
80005bd4:	f0058b53          	fmv.w.x	fs6,a1
80005bd8:	3f0005b7          	lui	a1,0x3f000
80005bdc:	f0058bd3          	fmv.w.x	fs7,a1
80005be0:	000205b7          	lui	a1,0x20
80005be4:	66750513          	addi	a0,a0,1639 # 66666667 <_extram_size+0x64666667>
80005be8:	cc2a                	sw	a0,24(sp)
80005bea:	7ff70513          	addi	a0,a4,2047 # fffff7ff <__AHB_SRAM_segment_end__+0xfdf77ff>
80005bee:	ca2a                	sw	a0,20(sp)
80005bf0:	55678513          	addi	a0,a5,1366 # 55555556 <_extram_size+0x53555556>
80005bf4:	c42a                	sw	a0,8(sp)
80005bf6:	51f68513          	addi	a0,a3,1311 # 51eb851f <_extram_size+0x4feb851f>
80005bfa:	c82a                	sw	a0,16(sp)
80005bfc:	02158513          	addi	a0,a1,33 # 20021 <__AHB_SRAM_segment_size__+0x18021>
80005c00:	ce2a                	sw	a0,28(sp)
80005c02:	04aa                	slli	s1,s1,0xa
80005c04:	d026                	sw	s1,32(sp)
80005c06:	84b2                	mv	s1,a2
80005c08:	4505                	li	a0,1
80005c0a:	052e                	slli	a0,a0,0xb
80005c0c:	c62a                	sw	a0,12(sp)
80005c0e:	af818d93          	addi	s11,gp,-1288 # 80003390 <.LJTI0_0>
80005c12:	000cc583          	lbu	a1,0(s9)
80005c16:	02500513          	li	a0,37
80005c1a:	00a58863          	beq	a1,a0,80005c2a <__SEGGER_RTL_vfprintf+0xa8>
80005c1e:	4c058be3          	beqz	a1,800068f4 <__SEGGER_RTL_vfprintf+0xd72>
80005c22:	0c85                	addi	s9,s9,1
80005c24:	854e                	mv	a0,s3
80005c26:	3349                	jal	800059a8 <__SEGGER_RTL_putc>
80005c28:	b7ed                	j	80005c12 <__SEGGER_RTL_vfprintf+0x90>
80005c2a:	4b01                	li	s6,0
80005c2c:	0c8d                	addi	s9,s9,3
80005c2e:	ffecc503          	lbu	a0,-2(s9)
80005c32:	fe050593          	addi	a1,a0,-32
80005c36:	00bd6b63          	bltu	s10,a1,80005c4c <__SEGGER_RTL_vfprintf+0xca>
80005c3a:	058a                	slli	a1,a1,0x2
80005c3c:	95ee                	add	a1,a1,s11
80005c3e:	4190                	lw	a2,0(a1)
80005c40:	08000593          	li	a1,128
80005c44:	8602                	jr	a2
80005c46:	04000593          	li	a1,64
80005c4a:	a831                	j	80005c66 <__SEGGER_RTL_vfprintf+0xe4>
80005c4c:	03851163          	bne	a0,s8,80005c6e <__SEGGER_RTL_vfprintf+0xec>
80005c50:	6585                	lui	a1,0x1
80005c52:	a811                	j	80005c66 <__SEGGER_RTL_vfprintf+0xe4>
80005c54:	45c1                	li	a1,16
80005c56:	a801                	j	80005c66 <__SEGGER_RTL_vfprintf+0xe4>
80005c58:	20000593          	li	a1,512
80005c5c:	a029                	j	80005c66 <__SEGGER_RTL_vfprintf+0xe4>
80005c5e:	65a1                	lui	a1,0x8
80005c60:	a019                	j	80005c66 <__SEGGER_RTL_vfprintf+0xe4>
80005c62:	02000593          	li	a1,32
80005c66:	00bb6b33          	or	s6,s6,a1
80005c6a:	0c85                	addi	s9,s9,1
80005c6c:	b7c9                	j	80005c2e <__SEGGER_RTL_vfprintf+0xac>
80005c6e:	fd050593          	addi	a1,a0,-48
80005c72:	0ff5f593          	zext.b	a1,a1
80005c76:	1cfd                	addi	s9,s9,-1
80005c78:	4625                	li	a2,9
80005c7a:	04b66263          	bltu	a2,a1,80005cbe <__SEGGER_RTL_vfprintf+0x13c>
80005c7e:	4581                	li	a1,0
80005c80:	0ff57613          	zext.b	a2,a0
80005c84:	000cc503          	lbu	a0,0(s9)
80005c88:	032585b3          	mul	a1,a1,s2
80005c8c:	95b2                	add	a1,a1,a2
80005c8e:	fd058593          	addi	a1,a1,-48 # 7fd0 <__FLASH_segment_used_size__+0x9e4>
80005c92:	fd050613          	addi	a2,a0,-48
80005c96:	0ff67613          	zext.b	a2,a2
80005c9a:	0c85                	addi	s9,s9,1
80005c9c:	ff2662e3          	bltu	a2,s2,80005c80 <__SEGGER_RTL_vfprintf+0xfe>
80005ca0:	a005                	j	80005cc0 <__SEGGER_RTL_vfprintf+0x13e>
80005ca2:	408c                	lw	a1,0(s1)
80005ca4:	0491                	addi	s1,s1,4
80005ca6:	fffcc503          	lbu	a0,-1(s9)
80005caa:	01b5d693          	srli	a3,a1,0x1b
80005cae:	8ac1                	andi	a3,a3,16
80005cb0:	0166eb33          	or	s6,a3,s6
80005cb4:	41f5d693          	srai	a3,a1,0x1f
80005cb8:	8db5                	xor	a1,a1,a3
80005cba:	8d95                	sub	a1,a1,a3
80005cbc:	a011                	j	80005cc0 <__SEGGER_RTL_vfprintf+0x13e>
80005cbe:	4581                	li	a1,0
80005cc0:	02e00613          	li	a2,46
80005cc4:	00c51f63          	bne	a0,a2,80005ce2 <__SEGGER_RTL_vfprintf+0x160>
80005cc8:	000cc503          	lbu	a0,0(s9)
80005ccc:	02a00613          	li	a2,42
80005cd0:	00c51b63          	bne	a0,a2,80005ce6 <__SEGGER_RTL_vfprintf+0x164>
80005cd4:	0004aa83          	lw	s5,0(s1)
80005cd8:	001cc503          	lbu	a0,1(s9)
80005cdc:	0491                	addi	s1,s1,4
80005cde:	0c89                	addi	s9,s9,2
80005ce0:	a825                	j	80005d18 <__SEGGER_RTL_vfprintf+0x196>
80005ce2:	4a81                	li	s5,0
80005ce4:	a099                	j	80005d2a <__SEGGER_RTL_vfprintf+0x1a8>
80005ce6:	fd050613          	addi	a2,a0,-48
80005cea:	0ff67613          	zext.b	a2,a2
80005cee:	0c85                	addi	s9,s9,1
80005cf0:	4a81                	li	s5,0
80005cf2:	46a5                	li	a3,9
80005cf4:	02c6e963          	bltu	a3,a2,80005d26 <__SEGGER_RTL_vfprintf+0x1a4>
80005cf8:	0ff57613          	zext.b	a2,a0
80005cfc:	000cc503          	lbu	a0,0(s9)
80005d00:	032a86b3          	mul	a3,s5,s2
80005d04:	9636                	add	a2,a2,a3
80005d06:	fd060a93          	addi	s5,a2,-48
80005d0a:	fd050613          	addi	a2,a0,-48
80005d0e:	0ff67613          	zext.b	a2,a2
80005d12:	0c85                	addi	s9,s9,1
80005d14:	ff2662e3          	bltu	a2,s2,80005cf8 <__SEGGER_RTL_vfprintf+0x176>
80005d18:	fffac613          	not	a2,s5
80005d1c:	827d                	srli	a2,a2,0x1f
80005d1e:	0622                	slli	a2,a2,0x8
80005d20:	00cb6b33          	or	s6,s6,a2
80005d24:	a019                	j	80005d2a <__SEGGER_RTL_vfprintf+0x1a8>
80005d26:	100b6b13          	ori	s6,s6,256
80005d2a:	f9850613          	addi	a2,a0,-104
80005d2e:	00761693          	slli	a3,a2,0x7
80005d32:	0662                	slli	a2,a2,0x18
80005d34:	8265                	srli	a2,a2,0x19
80005d36:	8e55                	or	a2,a2,a3
80005d38:	0ff67613          	zext.b	a2,a2
80005d3c:	46a5                	li	a3,9
80005d3e:	04c6ef63          	bltu	a3,a2,80005d9c <__SEGGER_RTL_vfprintf+0x21a>
80005d42:	060a                	slli	a2,a2,0x2
80005d44:	b3c18693          	addi	a3,gp,-1220 # 800033d4 <.LJTI0_1>
80005d48:	9636                	add	a2,a2,a3
80005d4a:	4210                	lw	a2,0(a2)
80005d4c:	8602                	jr	a2
80005d4e:	000cc503          	lbu	a0,0(s9)
80005d52:	0c85                	addi	s9,s9,1
80005d54:	a0a1                	j	80005d9c <__SEGGER_RTL_vfprintf+0x21a>
80005d56:	000cc503          	lbu	a0,0(s9)
80005d5a:	06c00613          	li	a2,108
80005d5e:	02c51863          	bne	a0,a2,80005d8e <__SEGGER_RTL_vfprintf+0x20c>
80005d62:	001cc503          	lbu	a0,1(s9)
80005d66:	0c89                	addi	s9,s9,2
80005d68:	a005                	j	80005d88 <__SEGGER_RTL_vfprintf+0x206>
80005d6a:	000cc503          	lbu	a0,0(s9)
80005d6e:	06800613          	li	a2,104
80005d72:	02c51263          	bne	a0,a2,80005d96 <__SEGGER_RTL_vfprintf+0x214>
80005d76:	001cc503          	lbu	a0,1(s9)
80005d7a:	0c89                	addi	s9,s9,2
80005d7c:	008b6b13          	ori	s6,s6,8
80005d80:	a831                	j	80005d9c <__SEGGER_RTL_vfprintf+0x21a>
80005d82:	000cc503          	lbu	a0,0(s9)
80005d86:	0c85                	addi	s9,s9,1
80005d88:	002b6b13          	ori	s6,s6,2
80005d8c:	a801                	j	80005d9c <__SEGGER_RTL_vfprintf+0x21a>
80005d8e:	0c85                	addi	s9,s9,1
80005d90:	001b6b13          	ori	s6,s6,1
80005d94:	a021                	j	80005d9c <__SEGGER_RTL_vfprintf+0x21a>
80005d96:	0c85                	addi	s9,s9,1
80005d98:	004b6b13          	ori	s6,s6,4
80005d9c:	00b02633          	sgtz	a2,a1
80005da0:	40c00633          	neg	a2,a2
80005da4:	00b67bb3          	and	s7,a2,a1
80005da8:	04600593          	li	a1,70
80005dac:	02a5d263          	bge	a1,a0,80005dd0 <__SEGGER_RTL_vfprintf+0x24e>
80005db0:	f9d50593          	addi	a1,a0,-99
80005db4:	4655                	li	a2,21
80005db6:	04b66863          	bltu	a2,a1,80005e06 <__SEGGER_RTL_vfprintf+0x284>
80005dba:	058a                	slli	a1,a1,0x2
80005dbc:	b6418613          	addi	a2,gp,-1180 # 800033fc <.LJTI0_2>
80005dc0:	95b2                	add	a1,a1,a2
80005dc2:	418c                	lw	a1,0(a1)
80005dc4:	8582                	jr	a1
80005dc6:	d402                	sw	zero,40(sp)
80005dc8:	6591                	lui	a1,0x4
80005dca:	00bb6a33          	or	s4,s6,a1
80005dce:	a231                	j	80005eda <__SEGGER_RTL_vfprintf+0x358>
80005dd0:	04400593          	li	a1,68
80005dd4:	02a5d263          	bge	a1,a0,80005df8 <__SEGGER_RTL_vfprintf+0x276>
80005dd8:	04500593          	li	a1,69
80005ddc:	04b50863          	beq	a0,a1,80005e2c <__SEGGER_RTL_vfprintf+0x2aa>
80005de0:	04600593          	li	a1,70
80005de4:	e2b517e3          	bne	a0,a1,80005c12 <__SEGGER_RTL_vfprintf+0x90>
80005de8:	6509                	lui	a0,0x2
80005dea:	00ab6b33          	or	s6,s6,a0
80005dee:	85a6                	mv	a1,s1
80005df0:	5502                	lw	a0,32(sp)
80005df2:	c0050513          	addi	a0,a0,-1024 # 1c00 <__NOR_CFG_OPTION_segment_size__+0x1000>
80005df6:	accd                	j	800060e8 <__SEGGER_RTL_vfprintf+0x566>
80005df8:	02500593          	li	a1,37
80005dfc:	5ab51063          	bne	a0,a1,8000639c <__SEGGER_RTL_vfprintf+0x81a>
80005e00:	02500593          	li	a1,37
80005e04:	b505                	j	80005c24 <__SEGGER_RTL_vfprintf+0xa2>
80005e06:	04700593          	li	a1,71
80005e0a:	2cb50a63          	beq	a0,a1,800060de <__SEGGER_RTL_vfprintf+0x55c>
80005e0e:	05800593          	li	a1,88
80005e12:	e0b510e3          	bne	a0,a1,80005c12 <__SEGGER_RTL_vfprintf+0x90>
80005e16:	6589                	lui	a1,0x2
80005e18:	00bb6b33          	or	s6,s6,a1
80005e1c:	07800593          	li	a1,120
80005e20:	08b50f63          	beq	a0,a1,80005ebe <__SEGGER_RTL_vfprintf+0x33c>
80005e24:	658d                	lui	a1,0x3
80005e26:	05858593          	addi	a1,a1,88 # 3058 <__BOOT_HEADER_segment_size__+0x1058>
80005e2a:	a869                	j	80005ec4 <__SEGGER_RTL_vfprintf+0x342>
80005e2c:	6509                	lui	a0,0x2
80005e2e:	00ab6b33          	or	s6,s6,a0
80005e32:	85a6                	mv	a1,s1
80005e34:	400b6493          	ori	s1,s6,1024
80005e38:	ac55                	j	800060ec <__SEGGER_RTL_vfprintf+0x56a>
80005e3a:	100b7593          	andi	a1,s6,256
80005e3e:	c199                	beqz	a1,80005e44 <__SEGGER_RTL_vfprintf+0x2c2>
80005e40:	dffb7b13          	andi	s6,s6,-513
80005e44:	d402                	sw	zero,40(sp)
80005e46:	8a5a                	mv	s4,s6
80005e48:	a849                	j	80005eda <__SEGGER_RTL_vfprintf+0x358>
80005e4a:	d25e                	sw	s7,36(sp)
80005e4c:	4b81                	li	s7,0
80005e4e:	0004ac03          	lw	s8,0(s1)
80005e52:	0491                	addi	s1,s1,4
80005e54:	018b1593          	slli	a1,s6,0x18
80005e58:	85fd                	srai	a1,a1,0x1f
80005e5a:	0235f593          	andi	a1,a1,35
80005e5e:	d42e                	sw	a1,40(sp)
80005e60:	100b6a13          	ori	s4,s6,256
80005e64:	4aa1                	li	s5,8
80005e66:	ac31                	j	80006082 <__SEGGER_RTL_vfprintf+0x500>
80005e68:	8aa6                	mv	s5,s1
80005e6a:	0004c483          	lbu	s1,0(s1)
80005e6e:	0a91                	addi	s5,s5,4
80005e70:	fffb8a13          	addi	s4,s7,-1
80005e74:	854e                	mv	a0,s3
80005e76:	85da                	mv	a1,s6
80005e78:	8652                	mv	a2,s4
80005e7a:	3115                	jal	80005a9e <__SEGGER_RTL_pre_padding>
80005e7c:	854e                	mv	a0,s3
80005e7e:	85a6                	mv	a1,s1
80005e80:	3625                	jal	800059a8 <__SEGGER_RTL_putc>
80005e82:	84d6                	mv	s1,s5
80005e84:	a649                	j	80006206 <__SEGGER_RTL_vfprintf+0x684>
80005e86:	4088                	lw	a0,0(s1)
80005e88:	008b7593          	andi	a1,s6,8
80005e8c:	50059b63          	bnez	a1,800063a2 <__SEGGER_RTL_vfprintf+0x820>
80005e90:	0009a583          	lw	a1,0(s3)
80005e94:	002b7413          	andi	s0,s6,2
80005e98:	54041c63          	bnez	s0,800063f0 <__SEGGER_RTL_vfprintf+0x86e>
80005e9c:	c10c                	sw	a1,0(a0)
80005e9e:	aba1                	j	800063f6 <__SEGGER_RTL_vfprintf+0x874>
80005ea0:	4088                	lw	a0,0(s1)
80005ea2:	0491                	addi	s1,s1,4
80005ea4:	ae11                	j	800061b8 <__SEGGER_RTL_vfprintf+0x636>
80005ea6:	100b7593          	andi	a1,s6,256
80005eaa:	8a5a                	mv	s4,s6
80005eac:	c199                	beqz	a1,80005eb2 <__SEGGER_RTL_vfprintf+0x330>
80005eae:	dffb7a13          	andi	s4,s6,-513
80005eb2:	0b62                	slli	s6,s6,0x18
80005eb4:	405b5593          	srai	a1,s6,0x5
80005eb8:	81f9                	srli	a1,a1,0x1e
80005eba:	0592                	slli	a1,a1,0x4
80005ebc:	a831                	j	80005ed8 <__SEGGER_RTL_vfprintf+0x356>
80005ebe:	658d                	lui	a1,0x3
80005ec0:	07858593          	addi	a1,a1,120 # 3078 <__BOOT_HEADER_segment_size__+0x1078>
80005ec4:	100b7613          	andi	a2,s6,256
80005ec8:	8a5a                	mv	s4,s6
80005eca:	c219                	beqz	a2,80005ed0 <__SEGGER_RTL_vfprintf+0x34e>
80005ecc:	dffb7a13          	andi	s4,s6,-513
80005ed0:	0b62                	slli	s6,s6,0x18
80005ed2:	41fb5613          	srai	a2,s6,0x1f
80005ed6:	8df1                	and	a1,a1,a2
80005ed8:	d42e                	sw	a1,40(sp)
80005eda:	002a7613          	andi	a2,s4,2
80005ede:	011a1693          	slli	a3,s4,0x11
80005ee2:	004a7593          	andi	a1,s4,4
80005ee6:	d25e                	sw	s7,36(sp)
80005ee8:	0006c663          	bltz	a3,80005ef4 <__SEGGER_RTL_vfprintf+0x372>
80005eec:	e20d                	bnez	a2,80005f0e <__SEGGER_RTL_vfprintf+0x38c>
80005eee:	00448693          	addi	a3,s1,4
80005ef2:	a02d                	j	80005f1c <__SEGGER_RTL_vfprintf+0x39a>
80005ef4:	e229                	bnez	a2,80005f36 <__SEGGER_RTL_vfprintf+0x3b4>
80005ef6:	0004ac03          	lw	s8,0(s1)
80005efa:	00448693          	addi	a3,s1,4
80005efe:	41fc5b93          	srai	s7,s8,0x1f
80005f02:	c5a1                	beqz	a1,80005f4a <__SEGGER_RTL_vfprintf+0x3c8>
80005f04:	010c1593          	slli	a1,s8,0x10
80005f08:	4105dc13          	srai	s8,a1,0x10
80005f0c:	a0b1                	j	80005f58 <__SEGGER_RTL_vfprintf+0x3d6>
80005f0e:	00748613          	addi	a2,s1,7
80005f12:	ff867493          	andi	s1,a2,-8
80005f16:	40d0                	lw	a2,4(s1)
80005f18:	00848693          	addi	a3,s1,8
80005f1c:	0004ac03          	lw	s8,0(s1)
80005f20:	e9a9                	bnez	a1,80005f72 <__SEGGER_RTL_vfprintf+0x3f0>
80005f22:	008a7593          	andi	a1,s4,8
80005f26:	c199                	beqz	a1,80005f2c <__SEGGER_RTL_vfprintf+0x3aa>
80005f28:	0ffc7c13          	zext.b	s8,s8
80005f2c:	818d                	srli	a1,a1,0x3
80005f2e:	15fd                	addi	a1,a1,-1
80005f30:	00c5fbb3          	and	s7,a1,a2
80005f34:	a095                	j	80005f98 <__SEGGER_RTL_vfprintf+0x416>
80005f36:	00748613          	addi	a2,s1,7
80005f3a:	9a61                	andi	a2,a2,-8
80005f3c:	00062c03          	lw	s8,0(a2)
80005f40:	00462b83          	lw	s7,4(a2)
80005f44:	00860693          	addi	a3,a2,8
80005f48:	fdd5                	bnez	a1,80005f04 <__SEGGER_RTL_vfprintf+0x382>
80005f4a:	008a7593          	andi	a1,s4,8
80005f4e:	c599                	beqz	a1,80005f5c <__SEGGER_RTL_vfprintf+0x3da>
80005f50:	018c1593          	slli	a1,s8,0x18
80005f54:	4185dc13          	srai	s8,a1,0x18
80005f58:	41f5db93          	srai	s7,a1,0x1f
80005f5c:	020bc063          	bltz	s7,80005f7c <__SEGGER_RTL_vfprintf+0x3fa>
80005f60:	020a7593          	andi	a1,s4,32
80005f64:	e59d                	bnez	a1,80005f92 <__SEGGER_RTL_vfprintf+0x410>
80005f66:	040a7593          	andi	a1,s4,64
80005f6a:	c59d                	beqz	a1,80005f98 <__SEGGER_RTL_vfprintf+0x416>
80005f6c:	02000593          	li	a1,32
80005f70:	a01d                	j	80005f96 <__SEGGER_RTL_vfprintf+0x414>
80005f72:	4b81                	li	s7,0
80005f74:	0c42                	slli	s8,s8,0x10
80005f76:	010c5c13          	srli	s8,s8,0x10
80005f7a:	a839                	j	80005f98 <__SEGGER_RTL_vfprintf+0x416>
80005f7c:	018035b3          	snez	a1,s8
80005f80:	41800c33          	neg	s8,s8
80005f84:	41700633          	neg	a2,s7
80005f88:	40b60bb3          	sub	s7,a2,a1
80005f8c:	02d00593          	li	a1,45
80005f90:	a019                	j	80005f96 <__SEGGER_RTL_vfprintf+0x414>
80005f92:	02b00593          	li	a1,43
80005f96:	d42e                	sw	a1,40(sp)
80005f98:	100a7593          	andi	a1,s4,256
80005f9c:	c199                	beqz	a1,80005fa2 <__SEGGER_RTL_vfprintf+0x420>
80005f9e:	dffa7a13          	andi	s4,s4,-513
80005fa2:	100a7593          	andi	a1,s4,256
80005fa6:	e191                	bnez	a1,80005faa <__SEGGER_RTL_vfprintf+0x428>
80005fa8:	4a85                	li	s5,1
80005faa:	f9c50593          	addi	a1,a0,-100 # 1f9c <__NOR_CFG_OPTION_segment_size__+0x139c>
80005fae:	4651                	li	a2,20
80005fb0:	0cb66463          	bltu	a2,a1,80006078 <__SEGGER_RTL_vfprintf+0x4f6>
80005fb4:	4672                	lw	a2,28(sp)
80005fb6:	00b65633          	srl	a2,a2,a1
80005fba:	8a05                	andi	a2,a2,1
80005fbc:	ea31                	bnez	a2,80006010 <__SEGGER_RTL_vfprintf+0x48e>
80005fbe:	00101637          	lui	a2,0x101
80005fc2:	00b65633          	srl	a2,a2,a1
80005fc6:	8a05                	andi	a2,a2,1
80005fc8:	ee45                	bnez	a2,80006080 <__SEGGER_RTL_vfprintf+0x4fe>
80005fca:	462d                	li	a2,11
80005fcc:	0ac59663          	bne	a1,a2,80006078 <__SEGGER_RTL_vfprintf+0x4f6>
80005fd0:	8736                	mv	a4,a3
80005fd2:	4b01                	li	s6,0
80005fd4:	017c6533          	or	a0,s8,s7
80005fd8:	c915                	beqz	a0,8000600c <__SEGGER_RTL_vfprintf+0x48a>
80005fda:	003c5513          	srli	a0,s8,0x3
80005fde:	01db9593          	slli	a1,s7,0x1d
80005fe2:	8dc9                	or	a1,a1,a0
80005fe4:	04610513          	addi	a0,sp,70
80005fe8:	007c7613          	andi	a2,s8,7
80005fec:	8c2e                	mv	s8,a1
80005fee:	0b05                	addi	s6,s6,1
80005ff0:	003bdb93          	srli	s7,s7,0x3
80005ff4:	818d                	srli	a1,a1,0x3
80005ff6:	03060613          	addi	a2,a2,48 # 101030 <__AXI_SRAM_segment_size__+0x81030>
80005ffa:	017c66b3          	or	a3,s8,s7
80005ffe:	00c50023          	sb	a2,0(a0)
80006002:	01db9613          	slli	a2,s7,0x1d
80006006:	8dd1                	or	a1,a1,a2
80006008:	0505                	addi	a0,a0,1
8000600a:	fef9                	bnez	a3,80005fe8 <__SEGGER_RTL_vfprintf+0x466>
8000600c:	d63a                	sw	a4,44(sp)
8000600e:	aca5                	j	80006286 <__SEGGER_RTL_vfprintf+0x704>
80006010:	d636                	sw	a3,44(sp)
80006012:	017c6533          	or	a0,s8,s7
80006016:	c171                	beqz	a0,800060da <__SEGGER_RTL_vfprintf+0x558>
80006018:	4b01                	li	s6,0
8000601a:	6521                	lui	a0,0x8
8000601c:	00aa74b3          	and	s1,s4,a0
80006020:	c085                	beqz	s1,80006040 <__SEGGER_RTL_vfprintf+0x4be>
80006022:	003b7513          	andi	a0,s6,3
80006026:	458d                	li	a1,3
80006028:	00b51c63          	bne	a0,a1,80006040 <__SEGGER_RTL_vfprintf+0x4be>
8000602c:	04610413          	addi	s0,sp,70
80006030:	01640533          	add	a0,s0,s6
80006034:	02c00593          	li	a1,44
80006038:	00b50023          	sb	a1,0(a0) # 8000 <__AHB_SRAM_segment_size__>
8000603c:	0b05                	addi	s6,s6,1
8000603e:	a019                	j	80006044 <__SEGGER_RTL_vfprintf+0x4c2>
80006040:	04610413          	addi	s0,sp,70
80006044:	4629                	li	a2,10
80006046:	8562                	mv	a0,s8
80006048:	85de                	mv	a1,s7
8000604a:	4681                	li	a3,0
8000604c:	2d6030ef          	jal	80009322 <__udivdi3>
80006050:	001bb613          	seqz	a2,s7
80006054:	032506b3          	mul	a3,a0,s2
80006058:	01640733          	add	a4,s0,s6
8000605c:	40dc06b3          	sub	a3,s8,a3
80006060:	00ac3793          	sltiu	a5,s8,10
80006064:	8e7d                	and	a2,a2,a5
80006066:	0306e693          	ori	a3,a3,48
8000606a:	00d70023          	sb	a3,0(a4)
8000606e:	0b05                	addi	s6,s6,1
80006070:	8c2a                	mv	s8,a0
80006072:	8bae                	mv	s7,a1
80006074:	d655                	beqz	a2,80006020 <__SEGGER_RTL_vfprintf+0x49e>
80006076:	ac01                	j	80006286 <__SEGGER_RTL_vfprintf+0x704>
80006078:	05800593          	li	a1,88
8000607c:	20b51363          	bne	a0,a1,80006282 <__SEGGER_RTL_vfprintf+0x700>
80006080:	84b6                	mv	s1,a3
80006082:	017c6533          	or	a0,s8,s7
80006086:	d626                	sw	s1,44(sp)
80006088:	c929                	beqz	a0,800060da <__SEGGER_RTL_vfprintf+0x558>
8000608a:	012a1593          	slli	a1,s4,0x12
8000608e:	8000a537          	lui	a0,0x8000a
80006092:	ee850513          	addi	a0,a0,-280 # 80009ee8 <__SEGGER_RTL_hex_lc>
80006096:	0005d663          	bgez	a1,800060a2 <__SEGGER_RTL_vfprintf+0x520>
8000609a:	8000a537          	lui	a0,0x8000a
8000609e:	ed850513          	addi	a0,a0,-296 # 80009ed8 <__SEGGER_RTL_hex_uc>
800060a2:	4b01                	li	s6,0
800060a4:	004c5593          	srli	a1,s8,0x4
800060a8:	01cb9613          	slli	a2,s7,0x1c
800060ac:	8e4d                	or	a2,a2,a1
800060ae:	04610593          	addi	a1,sp,70
800060b2:	00fc7693          	andi	a3,s8,15
800060b6:	8c32                	mv	s8,a2
800060b8:	004bdb93          	srli	s7,s7,0x4
800060bc:	8211                	srli	a2,a2,0x4
800060be:	96aa                	add	a3,a3,a0
800060c0:	017c6733          	or	a4,s8,s7
800060c4:	0006c683          	lbu	a3,0(a3)
800060c8:	01cb9793          	slli	a5,s7,0x1c
800060cc:	8e5d                	or	a2,a2,a5
800060ce:	0b05                	addi	s6,s6,1
800060d0:	00d58023          	sb	a3,0(a1)
800060d4:	0585                	addi	a1,a1,1
800060d6:	ff71                	bnez	a4,800060b2 <__SEGGER_RTL_vfprintf+0x530>
800060d8:	a27d                	j	80006286 <__SEGGER_RTL_vfprintf+0x704>
800060da:	4b01                	li	s6,0
800060dc:	a26d                	j	80006286 <__SEGGER_RTL_vfprintf+0x704>
800060de:	6509                	lui	a0,0x2
800060e0:	00ab6b33          	or	s6,s6,a0
800060e4:	85a6                	mv	a1,s1
800060e6:	5502                	lw	a0,32(sp)
800060e8:	00ab64b3          	or	s1,s6,a0
800060ec:	0024f513          	andi	a0,s1,2
800060f0:	ed11                	bnez	a0,8000610c <__SEGGER_RTL_vfprintf+0x58a>
800060f2:	00758513          	addi	a0,a1,7
800060f6:	ff857613          	andi	a2,a0,-8
800060fa:	4208                	lw	a0,0(a2)
800060fc:	424c                	lw	a1,4(a2)
800060fe:	0621                	addi	a2,a2,8
80006100:	d632                	sw	a2,44(sp)
80006102:	d0aff0ef          	jal	8000560c <__truncdfsf2>
80006106:	20a504d3          	fmv.s	fs1,fa0
8000610a:	a015                	j	8000612e <__SEGGER_RTL_vfprintf+0x5ac>
8000610c:	842e                	mv	s0,a1
8000610e:	4188                	lw	a0,0(a1)
80006110:	410c                	lw	a1,0(a0)
80006112:	4150                	lw	a2,4(a0)
80006114:	4514                	lw	a3,8(a0)
80006116:	4558                	lw	a4,12(a0)
80006118:	0411                	addi	s0,s0,4 # 41200004 <_extram_size+0x3f200004>
8000611a:	1808                	addi	a0,sp,48
8000611c:	d82e                	sw	a1,48(sp)
8000611e:	da32                	sw	a2,52(sp)
80006120:	dc36                	sw	a3,56(sp)
80006122:	de3a                	sw	a4,60(sp)
80006124:	118030ef          	jal	8000923c <__trunctfsf2>
80006128:	20a504d3          	fmv.s	fs1,fa0
8000612c:	d622                	sw	s0,44(sp)
8000612e:	1004f513          	andi	a0,s1,256
80006132:	e111                	bnez	a0,80006136 <__SEGGER_RTL_vfprintf+0x5b4>
80006134:	4a99                	li	s5,6
80006136:	000a9863          	bnez	s5,80006146 <__SEGGER_RTL_vfprintf+0x5c4>
8000613a:	5582                	lw	a1,32(sp)
8000613c:	00b4f533          	and	a0,s1,a1
80006140:	8d2d                	xor	a0,a0,a1
80006142:	00153a93          	seqz	s5,a0
80006146:	20948553          	fmv.s	fa0,fs1
8000614a:	d62ff0ef          	jal	800056ac <__SEGGER_RTL_float32_isinf>
8000614e:	c105                	beqz	a0,8000616e <__SEGGER_RTL_vfprintf+0x5ec>
80006150:	a1349553          	flt.s	a0,fs1,fs3
80006154:	6589                	lui	a1,0x2
80006156:	8de5                	and	a1,a1,s1
80006158:	cd0d                	beqz	a0,80006192 <__SEGGER_RTL_vfprintf+0x610>
8000615a:	8000a537          	lui	a0,0x8000a
8000615e:	e4650513          	addi	a0,a0,-442 # 80009e46 <.L.str.2>
80006162:	c9a1                	beqz	a1,800061b2 <__SEGGER_RTL_vfprintf+0x630>
80006164:	8000a537          	lui	a0,0x8000a
80006168:	e4150513          	addi	a0,a0,-447 # 80009e41 <.L.str.1>
8000616c:	a099                	j	800061b2 <__SEGGER_RTL_vfprintf+0x630>
8000616e:	20948553          	fmv.s	fa0,fs1
80006172:	d30ff0ef          	jal	800056a2 <__SEGGER_RTL_float32_isnan>
80006176:	c155                	beqz	a0,8000621a <__SEGGER_RTL_vfprintf+0x698>
80006178:	01249593          	slli	a1,s1,0x12
8000617c:	8000a537          	lui	a0,0x8000a
80006180:	efc50513          	addi	a0,a0,-260 # 80009efc <.L.str.6>
80006184:	0205d763          	bgez	a1,800061b2 <__SEGGER_RTL_vfprintf+0x630>
80006188:	8000a537          	lui	a0,0x8000a
8000618c:	ef850513          	addi	a0,a0,-264 # 80009ef8 <.L.str.5>
80006190:	a00d                	j	800061b2 <__SEGGER_RTL_vfprintf+0x630>
80006192:	c591                	beqz	a1,8000619e <__SEGGER_RTL_vfprintf+0x61c>
80006194:	8000a5b7          	lui	a1,0x8000a
80006198:	e4b58593          	addi	a1,a1,-437 # 80009e4b <.L.str.3>
8000619c:	a029                	j	800061a6 <__SEGGER_RTL_vfprintf+0x624>
8000619e:	8000a5b7          	lui	a1,0x8000a
800061a2:	e5058593          	addi	a1,a1,-432 # 80009e50 <.L.str.4>
800061a6:	00158513          	addi	a0,a1,1
800061aa:	0204f613          	andi	a2,s1,32
800061ae:	c211                	beqz	a2,800061b2 <__SEGGER_RTL_vfprintf+0x630>
800061b0:	852e                	mv	a0,a1
800061b2:	eff4fb13          	andi	s6,s1,-257
800061b6:	54b2                	lw	s1,44(sp)
800061b8:	16518413          	addi	s0,gp,357 # 800039fd <.L.str>
800061bc:	c111                	beqz	a0,800061c0 <__SEGGER_RTL_vfprintf+0x63e>
800061be:	842a                	mv	s0,a0
800061c0:	100b7513          	andi	a0,s6,256
800061c4:	e509                	bnez	a0,800061ce <__SEGGER_RTL_vfprintf+0x64c>
800061c6:	8522                	mv	a0,s0
800061c8:	2af030ef          	jal	80009c76 <strlen>
800061cc:	a029                	j	800061d6 <__SEGGER_RTL_vfprintf+0x654>
800061ce:	8522                	mv	a0,s0
800061d0:	85d6                	mv	a1,s5
800061d2:	efaff0ef          	jal	800058cc <strnlen>
800061d6:	8aaa                	mv	s5,a0
800061d8:	dffb7b13          	andi	s6,s6,-513
800061dc:	40ab8a33          	sub	s4,s7,a0
800061e0:	854e                	mv	a0,s3
800061e2:	85da                	mv	a1,s6
800061e4:	8652                	mv	a2,s4
800061e6:	3865                	jal	80005a9e <__SEGGER_RTL_pre_padding>
800061e8:	000a8f63          	beqz	s5,80006206 <__SEGGER_RTL_vfprintf+0x684>
800061ec:	8ba6                	mv	s7,s1
800061ee:	9aa2                	add	s5,s5,s0
800061f0:	00044583          	lbu	a1,0(s0)
800061f4:	00140493          	addi	s1,s0,1
800061f8:	854e                	mv	a0,s3
800061fa:	faeff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800061fe:	8426                	mv	s0,s1
80006200:	ff5498e3          	bne	s1,s5,800061f0 <__SEGGER_RTL_vfprintf+0x66e>
80006204:	84de                	mv	s1,s7
80006206:	010b7413          	andi	s0,s6,16
8000620a:	a00404e3          	beqz	s0,80005c12 <__SEGGER_RTL_vfprintf+0x90>
8000620e:	02000593          	li	a1,32
80006212:	854e                	mv	a0,s3
80006214:	8652                	mv	a2,s4
80006216:	3891                	jal	80005a6a <__SEGGER_RTL_print_padding>
80006218:	baed                	j	80005c12 <__SEGGER_RTL_vfprintf+0x90>
8000621a:	20948553          	fmv.s	fa0,fs1
8000621e:	c98ff0ef          	jal	800056b6 <__SEGGER_RTL_float32_isnormal>
80006222:	21398953          	fmv.s	fs2,fs3
80006226:	c119                	beqz	a0,8000622c <__SEGGER_RTL_vfprintf+0x6aa>
80006228:	20948953          	fmv.s	fs2,fs1
8000622c:	21290553          	fmv.s	fa0,fs2
80006230:	026030ef          	jal	80009256 <__SEGGER_RTL_float32_signbit>
80006234:	842a                	mv	s0,a0
80006236:	212904d3          	fmv.s	fs1,fs2
8000623a:	c119                	beqz	a0,80006240 <__SEGGER_RTL_vfprintf+0x6be>
8000623c:	212914d3          	fneg.s	fs1,fs2
80006240:	08e8                	addi	a0,sp,92
80006242:	20948553          	fmv.s	fa0,fs1
80006246:	c7aff0ef          	jal	800056c0 <frexpf>
8000624a:	4576                	lw	a0,92(sp)
8000624c:	00151593          	slli	a1,a0,0x1
80006250:	952e                	add	a0,a0,a1
80006252:	45e2                	lw	a1,24(sp)
80006254:	02b51533          	mulh	a0,a0,a1
80006258:	01f55593          	srli	a1,a0,0x1f
8000625c:	8509                	srai	a0,a0,0x2
8000625e:	952e                	add	a0,a0,a1
80006260:	a13925d3          	feq.s	a1,fs2,fs3
80006264:	ceaa                	sw	a0,92(sp)
80006266:	0e059163          	bnez	a1,80006348 <__SEGGER_RTL_vfprintf+0x7c6>
8000626a:	0505                	addi	a0,a0,1
8000626c:	efeff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
80006270:	a0951553          	flt.s	a0,fa0,fs1
80006274:	c161                	beqz	a0,80006334 <__SEGGER_RTL_vfprintf+0x7b2>
80006276:	4576                	lw	a0,92(sp)
80006278:	00150593          	addi	a1,a0,1
8000627c:	ceae                	sw	a1,92(sp)
8000627e:	0509                	addi	a0,a0,2
80006280:	b7f5                	j	8000626c <__SEGGER_RTL_vfprintf+0x6ea>
80006282:	4b01                	li	s6,0
80006284:	d636                	sw	a3,44(sp)
80006286:	416a8533          	sub	a0,s5,s6
8000628a:	5ba2                	lw	s7,40(sp)
8000628c:	100bb593          	sltiu	a1,s7,256
80006290:	001bb613          	seqz	a2,s7
80006294:	15f9                	addi	a1,a1,-2
80006296:	167d                	addi	a2,a2,-1
80006298:	8df1                	and	a1,a1,a2
8000629a:	00a02633          	sgtz	a2,a0
8000629e:	40c004b3          	neg	s1,a2
800062a2:	8ce9                	and	s1,s1,a0
800062a4:	009b0533          	add	a0,s6,s1
800062a8:	5412                	lw	s0,36(sp)
800062aa:	8c09                	sub	s0,s0,a0
800062ac:	200a7513          	andi	a0,s4,512
800062b0:	00b40ab3          	add	s5,s0,a1
800062b4:	05e00c13          	li	s8,94
800062b8:	e519                	bnez	a0,800062c6 <__SEGGER_RTL_vfprintf+0x744>
800062ba:	854e                	mv	a0,s3
800062bc:	85d2                	mv	a1,s4
800062be:	8656                	mv	a2,s5
800062c0:	fdeff0ef          	jal	80005a9e <__SEGGER_RTL_pre_padding>
800062c4:	4a81                	li	s5,0
800062c6:	04510413          	addi	s0,sp,69
800062ca:	10000513          	li	a0,256
800062ce:	00abe863          	bltu	s7,a0,800062de <__SEGGER_RTL_vfprintf+0x75c>
800062d2:	008bd593          	srli	a1,s7,0x8
800062d6:	854e                	mv	a0,s3
800062d8:	ed0ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800062dc:	a019                	j	800062e2 <__SEGGER_RTL_vfprintf+0x760>
800062de:	000b8663          	beqz	s7,800062ea <__SEGGER_RTL_vfprintf+0x768>
800062e2:	854e                	mv	a0,s3
800062e4:	85de                	mv	a1,s7
800062e6:	ec2ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800062ea:	854e                	mv	a0,s3
800062ec:	85d2                	mv	a1,s4
800062ee:	8656                	mv	a2,s5
800062f0:	faeff0ef          	jal	80005a9e <__SEGGER_RTL_pre_padding>
800062f4:	03000593          	li	a1,48
800062f8:	854e                	mv	a0,s3
800062fa:	8626                	mv	a2,s1
800062fc:	f6eff0ef          	jal	80005a6a <__SEGGER_RTL_print_padding>
80006300:	4b85                	li	s7,1
80006302:	01605d63          	blez	s6,8000631c <__SEGGER_RTL_vfprintf+0x79a>
80006306:	84da                	mv	s1,s6
80006308:	01640533          	add	a0,s0,s6
8000630c:	00054583          	lbu	a1,0(a0)
80006310:	1b7d                	addi	s6,s6,-1
80006312:	854e                	mv	a0,s3
80006314:	e94ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
80006318:	fe9be7e3          	bltu	s7,s1,80006306 <__SEGGER_RTL_vfprintf+0x784>
8000631c:	010a7513          	andi	a0,s4,16
80006320:	54b2                	lw	s1,44(sp)
80006322:	8e0508e3          	beqz	a0,80005c12 <__SEGGER_RTL_vfprintf+0x90>
80006326:	02000593          	li	a1,32
8000632a:	854e                	mv	a0,s3
8000632c:	8656                	mv	a2,s5
8000632e:	f3cff0ef          	jal	80005a6a <__SEGGER_RTL_print_padding>
80006332:	b0c5                	j	80005c12 <__SEGGER_RTL_vfprintf+0x90>
80006334:	4576                	lw	a0,92(sp)
80006336:	e34ff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
8000633a:	a0a49553          	flt.s	a0,fs1,fa0
8000633e:	c509                	beqz	a0,80006348 <__SEGGER_RTL_vfprintf+0x7c6>
80006340:	4576                	lw	a0,92(sp)
80006342:	157d                	addi	a0,a0,-1
80006344:	ceaa                	sw	a0,92(sp)
80006346:	bfc5                	j	80006336 <__SEGGER_RTL_vfprintf+0x7b4>
80006348:	00143513          	seqz	a0,s0
8000634c:	157d                	addi	a0,a0,-1
8000634e:	06057593          	andi	a1,a0,96
80006352:	4576                	lw	a0,92(sp)
80006354:	00b4eb33          	or	s6,s1,a1
80006358:	5582                	lw	a1,32(sp)
8000635a:	00bb7433          	and	s0,s6,a1
8000635e:	40000593          	li	a1,1024
80006362:	02b40563          	beq	s0,a1,8000638c <__SEGGER_RTL_vfprintf+0x80a>
80006366:	5582                	lw	a1,32(sp)
80006368:	00b41763          	bne	s0,a1,80006376 <__SEGGER_RTL_vfprintf+0x7f4>
8000636c:	03555063          	bge	a0,s5,8000638c <__SEGGER_RTL_vfprintf+0x80a>
80006370:	55ed                	li	a1,-5
80006372:	00a5dd63          	bge	a1,a0,8000638c <__SEGGER_RTL_vfprintf+0x80a>
80006376:	400b7593          	andi	a1,s6,1024
8000637a:	080b7693          	andi	a3,s6,128
8000637e:	d436                	sw	a3,40(sp)
80006380:	cdc5                	beqz	a1,80006438 <__SEGGER_RTL_vfprintf+0x8b6>
80006382:	45b9                	li	a1,14
80006384:	06a5dc63          	bge	a1,a0,800063fc <__SEGGER_RTL_vfprintf+0x87a>
80006388:	4a81                	li	s5,0
8000638a:	a07d                	j	80006438 <__SEGGER_RTL_vfprintf+0x8b6>
8000638c:	02600593          	li	a1,38
80006390:	54b2                	lw	s1,44(sp)
80006392:	00b51d63          	bne	a0,a1,800063ac <__SEGGER_RTL_vfprintf+0x82a>
80006396:	1944f4d3          	fdiv.s	fs1,fs1,fs4
8000639a:	a839                	j	800063b8 <__SEGGER_RTL_vfprintf+0x836>
8000639c:	86051be3          	bnez	a0,80005c12 <__SEGGER_RTL_vfprintf+0x90>
800063a0:	a371                	j	8000692c <__SEGGER_RTL_vfprintf+0xdaa>
800063a2:	0009a583          	lw	a1,0(s3)
800063a6:	00b50023          	sb	a1,0(a0)
800063aa:	a0b1                	j	800063f6 <__SEGGER_RTL_vfprintf+0x874>
800063ac:	40a00533          	neg	a0,a0
800063b0:	dbaff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
800063b4:	10a4f4d3          	fmul.s	fs1,fs1,fa0
800063b8:	a134a553          	feq.s	a0,fs1,fs3
800063bc:	16051563          	bnez	a0,80006526 <__SEGGER_RTL_vfprintf+0x9a4>
800063c0:	20948553          	fmv.s	fa0,fs1
800063c4:	ae8ff0ef          	jal	800056ac <__SEGGER_RTL_float32_isinf>
800063c8:	12050a63          	beqz	a0,800064fc <__SEGGER_RTL_vfprintf+0x97a>
800063cc:	a1349553          	flt.s	a0,fs1,fs3
800063d0:	6589                	lui	a1,0x2
800063d2:	00bb75b3          	and	a1,s6,a1
800063d6:	4e050163          	beqz	a0,800068b8 <__SEGGER_RTL_vfprintf+0xd36>
800063da:	8000a537          	lui	a0,0x8000a
800063de:	e4650513          	addi	a0,a0,-442 # 80009e46 <.L.str.2>
800063e2:	4e058b63          	beqz	a1,800068d8 <__SEGGER_RTL_vfprintf+0xd56>
800063e6:	8000a537          	lui	a0,0x8000a
800063ea:	e4150513          	addi	a0,a0,-447 # 80009e41 <.L.str.1>
800063ee:	a1ed                	j	800068d8 <__SEGGER_RTL_vfprintf+0xd56>
800063f0:	c10c                	sw	a1,0(a0)
800063f2:	00052223          	sw	zero,4(a0)
800063f6:	0491                	addi	s1,s1,4
800063f8:	81bff06f          	j	80005c12 <__SEGGER_RTL_vfprintf+0x90>
800063fc:	fff54593          	not	a1,a0
80006400:	95d6                	add	a1,a1,s5
80006402:	4641                	li	a2,16
80006404:	8aae                	mv	s5,a1
80006406:	00c5c363          	blt	a1,a2,8000640c <__SEGGER_RTL_vfprintf+0x88a>
8000640a:	4ac1                	li	s5,16
8000640c:	e695                	bnez	a3,80006438 <__SEGGER_RTL_vfprintf+0x8b6>
8000640e:	c58d                	beqz	a1,80006438 <__SEGGER_RTL_vfprintf+0x8b6>
80006410:	8556                	mv	a0,s5
80006412:	d58ff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
80006416:	10a4f7d3          	fmul.s	fa5,fs1,fa0
8000641a:	0177f553          	fadd.s	fa0,fa5,fs7
8000641e:	68d020ef          	jal	800092aa <floorf>
80006422:	208405d3          	fmv.s	fa1,fs0
80006426:	ad0ff0ef          	jal	800056f6 <fmodf>
8000642a:	a1352553          	feq.s	a0,fa0,fs3
8000642e:	c501                	beqz	a0,80006436 <__SEGGER_RTL_vfprintf+0x8b4>
80006430:	1afd                	addi	s5,s5,-1
80006432:	fc0a9fe3          	bnez	s5,80006410 <__SEGGER_RTL_vfprintf+0x88e>
80006436:	4576                	lw	a0,92(sp)
80006438:	415005b3          	neg	a1,s5
8000643c:	1541                	addi	a0,a0,-16
8000643e:	00a5c363          	blt	a1,a0,80006444 <__SEGGER_RTL_vfprintf+0x8c2>
80006442:	852e                	mv	a0,a1
80006444:	d26ff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
80006448:	557d                	li	a0,-1
8000644a:	615020ef          	jal	8000925e <ldexpf>
8000644e:	4576                	lw	a0,92(sp)
80006450:	00a4f4d3          	fadd.s	fs1,fs1,fa0
80006454:	0505                	addi	a0,a0,1
80006456:	d14ff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
8000645a:	4576                	lw	a0,92(sp)
8000645c:	a09505d3          	fle.s	a1,fa0,fs1
80006460:	8c5e                	mv	s8,s7
80006462:	952e                	add	a0,a0,a1
80006464:	02054563          	bltz	a0,8000648e <__SEGGER_RTL_vfprintf+0x90c>
80006468:	45c5                	li	a1,17
8000646a:	02b56663          	bltu	a0,a1,80006496 <__SEGGER_RTL_vfprintf+0x914>
8000646e:	ff050593          	addi	a1,a0,-16
80006472:	ceae                	sw	a1,92(sp)
80006474:	40ad0533          	sub	a0,s10,a0
80006478:	cf2ff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
8000647c:	10a4f553          	fmul.s	fa0,fs1,fa0
80006480:	4f1020ef          	jal	80009170 <__fixunssfdi>
80006484:	842a                	mv	s0,a0
80006486:	84ae                	mv	s1,a1
80006488:	213984d3          	fmv.s	fs1,fs3
8000648c:	a005                	j	800064ac <__SEGGER_RTL_vfprintf+0x92a>
8000648e:	4401                	li	s0,0
80006490:	4481                	li	s1,0
80006492:	ce82                	sw	zero,92(sp)
80006494:	a821                	j	800064ac <__SEGGER_RTL_vfprintf+0x92a>
80006496:	ce82                	sw	zero,92(sp)
80006498:	20948553          	fmv.s	fa0,fs1
8000649c:	4d5020ef          	jal	80009170 <__fixunssfdi>
800064a0:	842a                	mv	s0,a0
800064a2:	84ae                	mv	s1,a1
800064a4:	868ff0ef          	jal	8000550c <__floatundisf>
800064a8:	08a4f4d3          	fsub.s	fs1,fs1,fa0
800064ac:	4b81                	li	s7,0
800064ae:	bffb7a13          	andi	s4,s6,-1025
800064b2:	418a8533          	sub	a0,s5,s8
800064b6:	800035b7          	lui	a1,0x80003
800064ba:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
800064be:	05a1                	addi	a1,a1,8
800064c0:	56a2                	lw	a3,40(sp)
800064c2:	41d0                	lw	a2,4(a1)
800064c4:	00c48563          	beq	s1,a2,800064ce <__SEGGER_RTL_vfprintf+0x94c>
800064c8:	00c4b633          	sltu	a2,s1,a2
800064cc:	a021                	j	800064d4 <__SEGGER_RTL_vfprintf+0x952>
800064ce:	4190                	lw	a2,0(a1)
800064d0:	00c43633          	sltu	a2,s0,a2
800064d4:	0505                	addi	a0,a0,1
800064d6:	0b85                	addi	s7,s7,1
800064d8:	05a1                	addi	a1,a1,8
800064da:	d665                	beqz	a2,800064c2 <__SEGGER_RTL_vfprintf+0x940>
800064dc:	45f6                	lw	a1,92(sp)
800064de:	00dae633          	or	a2,s5,a3
800064e2:	060b7693          	andi	a3,s6,96
800064e6:	00163613          	seqz	a2,a2
800064ea:	00d036b3          	snez	a3,a3
800064ee:	fff6c693          	not	a3,a3
800064f2:	9636                	add	a2,a2,a3
800064f4:	8e0d                	sub	a2,a2,a1
800064f6:	40a60c33          	sub	s8,a2,a0
800064fa:	aa95                	j	8000666e <__SEGGER_RTL_vfprintf+0xaec>
800064fc:	4576                	lw	a0,92(sp)
800064fe:	a09405d3          	fle.s	a1,fs0,fs1
80006502:	c981                	beqz	a1,80006512 <__SEGGER_RTL_vfprintf+0x990>
80006504:	1884f4d3          	fdiv.s	fs1,fs1,fs0
80006508:	a09405d3          	fle.s	a1,fs0,fs1
8000650c:	0505                	addi	a0,a0,1
8000650e:	f9fd                	bnez	a1,80006504 <__SEGGER_RTL_vfprintf+0x982>
80006510:	ceaa                	sw	a0,92(sp)
80006512:	a15495d3          	flt.s	a1,fs1,fs5
80006516:	c981                	beqz	a1,80006526 <__SEGGER_RTL_vfprintf+0x9a4>
80006518:	1084f4d3          	fmul.s	fs1,fs1,fs0
8000651c:	a15495d3          	flt.s	a1,fs1,fs5
80006520:	157d                	addi	a0,a0,-1
80006522:	f9fd                	bnez	a1,80006518 <__SEGGER_RTL_vfprintf+0x996>
80006524:	ceaa                	sw	a0,92(sp)
80006526:	001ab513          	seqz	a0,s5
8000652a:	5582                	lw	a1,32(sp)
8000652c:	8da1                	xor	a1,a1,s0
8000652e:	0015b593          	seqz	a1,a1
80006532:	40ba8ab3          	sub	s5,s5,a1
80006536:	157d                	addi	a0,a0,-1
80006538:	01557a33          	and	s4,a0,s5
8000653c:	41400533          	neg	a0,s4
80006540:	c2aff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
80006544:	557d                	li	a0,-1
80006546:	519020ef          	jal	8000925e <ldexpf>
8000654a:	00a4f4d3          	fadd.s	fs1,fs1,fa0
8000654e:	a0940553          	fle.s	a0,fs0,fs1
80006552:	c511                	beqz	a0,8000655e <__SEGGER_RTL_vfprintf+0x9dc>
80006554:	4576                	lw	a0,92(sp)
80006556:	0505                	addi	a0,a0,1
80006558:	ceaa                	sw	a0,92(sp)
8000655a:	1884f4d3          	fdiv.s	fs1,fs1,fs0
8000655e:	060a0363          	beqz	s4,800065c4 <__SEGGER_RTL_vfprintf+0xa42>
80006562:	5502                	lw	a0,32(sp)
80006564:	c8050513          	addi	a0,a0,-896
80006568:	00ab7533          	and	a0,s6,a0
8000656c:	45b2                	lw	a1,12(sp)
8000656e:	04b51c63          	bne	a0,a1,800065c6 <__SEGGER_RTL_vfprintf+0xa44>
80006572:	4541                	li	a0,16
80006574:	00aa4363          	blt	s4,a0,8000657a <__SEGGER_RTL_vfprintf+0x9f8>
80006578:	4a41                	li	s4,16
8000657a:	8552                	mv	a0,s4
8000657c:	beeff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
80006580:	10a4f553          	fmul.s	fa0,fs1,fa0
80006584:	3ed020ef          	jal	80009170 <__fixunssfdi>
80006588:	84aa                	mv	s1,a0
8000658a:	8d4d                	or	a0,a0,a1
8000658c:	cd05                	beqz	a0,800065c4 <__SEGGER_RTL_vfprintf+0xa42>
8000658e:	842e                	mv	s0,a1
80006590:	4629                	li	a2,10
80006592:	8526                	mv	a0,s1
80006594:	85a2                	mv	a1,s0
80006596:	4681                	li	a3,0
80006598:	58b020ef          	jal	80009322 <__udivdi3>
8000659c:	03258633          	mul	a2,a1,s2
800065a0:	032536b3          	mulhu	a3,a0,s2
800065a4:	9636                	add	a2,a2,a3
800065a6:	032506b3          	mul	a3,a0,s2
800065aa:	8c11                	sub	s0,s0,a2
800065ac:	00d4b633          	sltu	a2,s1,a3
800065b0:	8c11                	sub	s0,s0,a2
800065b2:	8c95                	sub	s1,s1,a3
800065b4:	8c45                	or	s0,s0,s1
800065b6:	32041463          	bnez	s0,800068de <__SEGGER_RTL_vfprintf+0xd5c>
800065ba:	1a7d                	addi	s4,s4,-1
800065bc:	84aa                	mv	s1,a0
800065be:	842e                	mv	s0,a1
800065c0:	fc0a18e3          	bnez	s4,80006590 <__SEGGER_RTL_vfprintf+0xa0e>
800065c4:	4a81                	li	s5,0
800065c6:	080b7593          	andi	a1,s6,128
800065ca:	415b8633          	sub	a2,s7,s5
800065ce:	4576                	lw	a0,92(sp)
800065d0:	00bae5b3          	or	a1,s5,a1
800065d4:	00b035b3          	snez	a1,a1
800065d8:	40b605b3          	sub	a1,a2,a1
800065dc:	013b1613          	slli	a2,s6,0x13
800065e0:	15ed                	addi	a1,a1,-5
800065e2:	00064463          	bltz	a2,800065ea <__SEGGER_RTL_vfprintf+0xa68>
800065e6:	4b85                	li	s7,1
800065e8:	a881                	j	80006638 <__SEGGER_RTL_vfprintf+0xab6>
800065ea:	4622                	lw	a2,8(sp)
800065ec:	02c51633          	mulh	a2,a0,a2
800065f0:	01f65693          	srli	a3,a2,0x1f
800065f4:	9636                	add	a2,a2,a3
800065f6:	00161693          	slli	a3,a2,0x1
800065fa:	40c50633          	sub	a2,a0,a2
800065fe:	8e15                	sub	a2,a2,a3
80006600:	0609                	addi	a2,a2,2
80006602:	060a                	slli	a2,a2,0x2
80006604:	bbc18693          	addi	a3,gp,-1092 # 80003454 <.LJTI0_3>
80006608:	9636                	add	a2,a2,a3
8000660a:	4218                	lw	a4,0(a2)
8000660c:	4609                	li	a2,2
8000660e:	56fd                	li	a3,-1
80006610:	4b85                	li	s7,1
80006612:	208407d3          	fmv.s	fa5,fs0
80006616:	8702                	jr	a4
80006618:	460d                	li	a2,3
8000661a:	56f9                	li	a3,-2
8000661c:	216b07d3          	fmv.s	fa5,fs6
80006620:	10f4f4d3          	fmul.s	fs1,fs1,fa5
80006624:	9536                	add	a0,a0,a3
80006626:	ceaa                	sw	a0,92(sp)
80006628:	95b6                	add	a1,a1,a3
8000662a:	8bb2                	mv	s7,a2
8000662c:	01502633          	sgtz	a2,s5
80006630:	40c00633          	neg	a2,a2
80006634:	01567ab3          	and	s5,a2,s5
80006638:	4652                	lw	a2,20(sp)
8000663a:	00cb7a33          	and	s4,s6,a2
8000663e:	060b7613          	andi	a2,s6,96
80006642:	00c03633          	snez	a2,a2
80006646:	40c58433          	sub	s0,a1,a2
8000664a:	9f2ff0ef          	jal	8000583c <abs>
8000664e:	06452513          	slti	a0,a0,100
80006652:	00154513          	xori	a0,a0,1
80006656:	40a40c33          	sub	s8,s0,a0
8000665a:	20948553          	fmv.s	fa0,fs1
8000665e:	313020ef          	jal	80009170 <__fixunssfdi>
80006662:	842a                	mv	s0,a0
80006664:	84ae                	mv	s1,a1
80006666:	ea7fe0ef          	jal	8000550c <__floatundisf>
8000666a:	08a4f4d3          	fsub.s	fs1,fs1,fa0
8000666e:	01802533          	sgtz	a0,s8
80006672:	40a00533          	neg	a0,a0
80006676:	210a7593          	andi	a1,s4,528
8000667a:	01857b33          	and	s6,a0,s8
8000667e:	e999                	bnez	a1,80006694 <__SEGGER_RTL_vfprintf+0xb12>
80006680:	01805a63          	blez	s8,80006694 <__SEGGER_RTL_vfprintf+0xb12>
80006684:	1b7d                	addi	s6,s6,-1
80006686:	02000593          	li	a1,32
8000668a:	854e                	mv	a0,s3
8000668c:	b1cff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
80006690:	fe0b1ae3          	bnez	s6,80006684 <__SEGGER_RTL_vfprintf+0xb02>
80006694:	05e00c13          	li	s8,94
80006698:	020a7593          	andi	a1,s4,32
8000669c:	040a7513          	andi	a0,s4,64
800066a0:	e589                	bnez	a1,800066aa <__SEGGER_RTL_vfprintf+0xb28>
800066a2:	cd09                	beqz	a0,800066bc <__SEGGER_RTL_vfprintf+0xb3a>
800066a4:	02000593          	li	a1,32
800066a8:	a039                	j	800066b6 <__SEGGER_RTL_vfprintf+0xb34>
800066aa:	c501                	beqz	a0,800066b2 <__SEGGER_RTL_vfprintf+0xb30>
800066ac:	02d00593          	li	a1,45
800066b0:	a019                	j	800066b6 <__SEGGER_RTL_vfprintf+0xb34>
800066b2:	02b00593          	li	a1,43
800066b6:	854e                	mv	a0,s3
800066b8:	af0ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800066bc:	010a7513          	andi	a0,s4,16
800066c0:	e919                	bnez	a0,800066d6 <__SEGGER_RTL_vfprintf+0xb54>
800066c2:	000b0a63          	beqz	s6,800066d6 <__SEGGER_RTL_vfprintf+0xb54>
800066c6:	1b7d                	addi	s6,s6,-1
800066c8:	03000593          	li	a1,48
800066cc:	854e                	mv	a0,s3
800066ce:	adaff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800066d2:	fe0b1ae3          	bnez	s6,800066c6 <__SEGGER_RTL_vfprintf+0xb44>
800066d6:	1bfd                	addi	s7,s7,-1
800066d8:	003b9513          	slli	a0,s7,0x3
800066dc:	800035b7          	lui	a1,0x80003
800066e0:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
800066e4:	95aa                	add	a1,a1,a0
800066e6:	41c8                	lw	a0,4(a1)
800066e8:	418c                	lw	a1,0(a1)
800066ea:	02a48863          	beq	s1,a0,8000671a <__SEGGER_RTL_vfprintf+0xb98>
800066ee:	00a4b633          	sltu	a2,s1,a0
800066f2:	e61d                	bnez	a2,80006720 <__SEGGER_RTL_vfprintf+0xb9e>
800066f4:	03000613          	li	a2,48
800066f8:	00b436b3          	sltu	a3,s0,a1
800066fc:	8c89                	sub	s1,s1,a0
800066fe:	8c95                	sub	s1,s1,a3
80006700:	8c0d                	sub	s0,s0,a1
80006702:	00a48563          	beq	s1,a0,8000670c <__SEGGER_RTL_vfprintf+0xb8a>
80006706:	00a4b6b3          	sltu	a3,s1,a0
8000670a:	a019                	j	80006710 <__SEGGER_RTL_vfprintf+0xb8e>
8000670c:	00b436b3          	sltu	a3,s0,a1
80006710:	0605                	addi	a2,a2,1
80006712:	d2fd                	beqz	a3,800066f8 <__SEGGER_RTL_vfprintf+0xb76>
80006714:	0ff67593          	zext.b	a1,a2
80006718:	a031                	j	80006724 <__SEGGER_RTL_vfprintf+0xba2>
8000671a:	00b43633          	sltu	a2,s0,a1
8000671e:	da79                	beqz	a2,800066f4 <__SEGGER_RTL_vfprintf+0xb72>
80006720:	03000593          	li	a1,48
80006724:	854e                	mv	a0,s3
80006726:	a82ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000672a:	fa0b96e3          	bnez	s7,800066d6 <__SEGGER_RTL_vfprintf+0xb54>
8000672e:	5502                	lw	a0,32(sp)
80006730:	c0050513          	addi	a0,a0,-1024
80006734:	00aa7433          	and	s0,s4,a0
80006738:	cc01                	beqz	s0,80006750 <__SEGGER_RTL_vfprintf+0xbce>
8000673a:	4576                	lw	a0,92(sp)
8000673c:	00a05a63          	blez	a0,80006750 <__SEGGER_RTL_vfprintf+0xbce>
80006740:	157d                	addi	a0,a0,-1
80006742:	ceaa                	sw	a0,92(sp)
80006744:	03000593          	li	a1,48
80006748:	854e                	mv	a0,s3
8000674a:	a5eff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000674e:	b7f5                	j	8000673a <__SEGGER_RTL_vfprintf+0xbb8>
80006750:	080a7513          	andi	a0,s4,128
80006754:	00aae533          	or	a0,s5,a0
80006758:	54b2                	lw	s1,44(sp)
8000675a:	cd55                	beqz	a0,80006816 <__SEGGER_RTL_vfprintf+0xc94>
8000675c:	02e00593          	li	a1,46
80006760:	854e                	mv	a0,s3
80006762:	a46ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
80006766:	45c1                	li	a1,16
80006768:	8556                	mv	a0,s5
8000676a:	00bac363          	blt	s5,a1,80006770 <__SEGGER_RTL_vfprintf+0xbee>
8000676e:	4541                	li	a0,16
80006770:	00a025b3          	sgtz	a1,a0
80006774:	4676                	lw	a2,92(sp)
80006776:	40b005b3          	neg	a1,a1
8000677a:	00a5fbb3          	and	s7,a1,a0
8000677e:	00143513          	seqz	a0,s0
80006782:	157d                	addi	a0,a0,-1
80006784:	8d71                	and	a0,a0,a2
80006786:	40ab8533          	sub	a0,s7,a0
8000678a:	9e0ff0ef          	jal	8000596a <__SEGGER_RTL_pow10f>
8000678e:	07505563          	blez	s5,800067f8 <__SEGGER_RTL_vfprintf+0xc76>
80006792:	10a4f553          	fmul.s	fa0,fs1,fa0
80006796:	1db020ef          	jal	80009170 <__fixunssfdi>
8000679a:	842a                	mv	s0,a0
8000679c:	84ae                	mv	s1,a1
8000679e:	8c5e                	mv	s8,s7
800067a0:	1c7d                	addi	s8,s8,-1
800067a2:	003c1513          	slli	a0,s8,0x3
800067a6:	800035b7          	lui	a1,0x80003
800067aa:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
800067ae:	95aa                	add	a1,a1,a0
800067b0:	41c8                	lw	a0,4(a1)
800067b2:	418c                	lw	a1,0(a1)
800067b4:	02a48863          	beq	s1,a0,800067e4 <__SEGGER_RTL_vfprintf+0xc62>
800067b8:	00a4b633          	sltu	a2,s1,a0
800067bc:	e61d                	bnez	a2,800067ea <__SEGGER_RTL_vfprintf+0xc68>
800067be:	03000613          	li	a2,48
800067c2:	00b436b3          	sltu	a3,s0,a1
800067c6:	8c89                	sub	s1,s1,a0
800067c8:	8c95                	sub	s1,s1,a3
800067ca:	8c0d                	sub	s0,s0,a1
800067cc:	00a48563          	beq	s1,a0,800067d6 <__SEGGER_RTL_vfprintf+0xc54>
800067d0:	00a4b6b3          	sltu	a3,s1,a0
800067d4:	a019                	j	800067da <__SEGGER_RTL_vfprintf+0xc58>
800067d6:	00b436b3          	sltu	a3,s0,a1
800067da:	0605                	addi	a2,a2,1
800067dc:	d2fd                	beqz	a3,800067c2 <__SEGGER_RTL_vfprintf+0xc40>
800067de:	0ff67593          	zext.b	a1,a2
800067e2:	a031                	j	800067ee <__SEGGER_RTL_vfprintf+0xc6c>
800067e4:	00b43633          	sltu	a2,s0,a1
800067e8:	da79                	beqz	a2,800067be <__SEGGER_RTL_vfprintf+0xc3c>
800067ea:	03000593          	li	a1,48
800067ee:	854e                	mv	a0,s3
800067f0:	9b8ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800067f4:	fa0c16e3          	bnez	s8,800067a0 <__SEGGER_RTL_vfprintf+0xc1e>
800067f8:	417a8533          	sub	a0,s5,s7
800067fc:	05e00c13          	li	s8,94
80006800:	54b2                	lw	s1,44(sp)
80006802:	c911                	beqz	a0,80006816 <__SEGGER_RTL_vfprintf+0xc94>
80006804:	415b8433          	sub	s0,s7,s5
80006808:	03000593          	li	a1,48
8000680c:	854e                	mv	a0,s3
8000680e:	99aff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
80006812:	0405                	addi	s0,s0,1
80006814:	f875                	bnez	s0,80006808 <__SEGGER_RTL_vfprintf+0xc86>
80006816:	400a7513          	andi	a0,s4,1024
8000681a:	c579                	beqz	a0,800068e8 <__SEGGER_RTL_vfprintf+0xd66>
8000681c:	0a4a                	slli	s4,s4,0x12
8000681e:	41fa5513          	srai	a0,s4,0x1f
80006822:	9901                	andi	a0,a0,-32
80006824:	06550593          	addi	a1,a0,101
80006828:	854e                	mv	a0,s3
8000682a:	97eff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000682e:	4576                	lw	a0,92(sp)
80006830:	00054963          	bltz	a0,80006842 <__SEGGER_RTL_vfprintf+0xcc0>
80006834:	02b00593          	li	a1,43
80006838:	854e                	mv	a0,s3
8000683a:	96eff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000683e:	4576                	lw	a0,92(sp)
80006840:	a811                	j	80006854 <__SEGGER_RTL_vfprintf+0xcd2>
80006842:	02d00593          	li	a1,45
80006846:	854e                	mv	a0,s3
80006848:	960ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000684c:	4576                	lw	a0,92(sp)
8000684e:	40a00533          	neg	a0,a0
80006852:	ceaa                	sw	a0,92(sp)
80006854:	06400493          	li	s1,100
80006858:	02954663          	blt	a0,s1,80006884 <__SEGGER_RTL_vfprintf+0xd02>
8000685c:	4442                	lw	s0,16(sp)
8000685e:	02853533          	mulhu	a0,a0,s0
80006862:	8115                	srli	a0,a0,0x5
80006864:	03050593          	addi	a1,a0,48
80006868:	854e                	mv	a0,s3
8000686a:	93eff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000686e:	4576                	lw	a0,92(sp)
80006870:	028515b3          	mulh	a1,a0,s0
80006874:	01f5d613          	srli	a2,a1,0x1f
80006878:	8595                	srai	a1,a1,0x5
8000687a:	95b2                	add	a1,a1,a2
8000687c:	029585b3          	mul	a1,a1,s1
80006880:	8d0d                	sub	a0,a0,a1
80006882:	ceaa                	sw	a0,92(sp)
80006884:	54b2                	lw	s1,44(sp)
80006886:	4462                	lw	s0,24(sp)
80006888:	02851533          	mulh	a0,a0,s0
8000688c:	01f55593          	srli	a1,a0,0x1f
80006890:	8509                	srai	a0,a0,0x2
80006892:	952e                	add	a0,a0,a1
80006894:	03050593          	addi	a1,a0,48
80006898:	854e                	mv	a0,s3
8000689a:	90eff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
8000689e:	4576                	lw	a0,92(sp)
800068a0:	028515b3          	mulh	a1,a0,s0
800068a4:	01f5d613          	srli	a2,a1,0x1f
800068a8:	8589                	srai	a1,a1,0x2
800068aa:	95b2                	add	a1,a1,a2
800068ac:	032585b3          	mul	a1,a1,s2
800068b0:	8d0d                	sub	a0,a0,a1
800068b2:	03050593          	addi	a1,a0,48
800068b6:	a035                	j	800068e2 <__SEGGER_RTL_vfprintf+0xd60>
800068b8:	c591                	beqz	a1,800068c4 <__SEGGER_RTL_vfprintf+0xd42>
800068ba:	8000a5b7          	lui	a1,0x8000a
800068be:	e4b58593          	addi	a1,a1,-437 # 80009e4b <.L.str.3>
800068c2:	a029                	j	800068cc <__SEGGER_RTL_vfprintf+0xd4a>
800068c4:	8000a5b7          	lui	a1,0x8000a
800068c8:	e5058593          	addi	a1,a1,-432 # 80009e50 <.L.str.4>
800068cc:	00158513          	addi	a0,a1,1
800068d0:	020b7613          	andi	a2,s6,32
800068d4:	c211                	beqz	a2,800068d8 <__SEGGER_RTL_vfprintf+0xd56>
800068d6:	852e                	mv	a0,a1
800068d8:	effb7b13          	andi	s6,s6,-257
800068dc:	b8f1                	j	800061b8 <__SEGGER_RTL_vfprintf+0x636>
800068de:	8ad2                	mv	s5,s4
800068e0:	b1dd                	j	800065c6 <__SEGGER_RTL_vfprintf+0xa44>
800068e2:	854e                	mv	a0,s3
800068e4:	8c4ff0ef          	jal	800059a8 <__SEGGER_RTL_putc>
800068e8:	b20b0563          	beqz	s6,80005c12 <__SEGGER_RTL_vfprintf+0x90>
800068ec:	1b7d                	addi	s6,s6,-1
800068ee:	02000593          	li	a1,32
800068f2:	bfc5                	j	800068e2 <__SEGGER_RTL_vfprintf+0xd60>
800068f4:	00c9a503          	lw	a0,12(s3)
800068f8:	c911                	beqz	a0,8000690c <__SEGGER_RTL_vfprintf+0xd8a>
800068fa:	0009a583          	lw	a1,0(s3)
800068fe:	0049a603          	lw	a2,4(s3)
80006902:	00c5f563          	bgeu	a1,a2,8000690c <__SEGGER_RTL_vfprintf+0xd8a>
80006906:	952e                	add	a0,a0,a1
80006908:	00050023          	sb	zero,0(a0)
8000690c:	854e                	mv	a0,s3
8000690e:	93aff0ef          	jal	80005a48 <__SEGGER_RTL_prin_flush>
80006912:	0009a503          	lw	a0,0(s3)
80006916:	7476                	flw	fs0,124(sp)
80006918:	74e6                	flw	fs1,120(sp)
8000691a:	7956                	flw	fs2,116(sp)
8000691c:	79c6                	flw	fs3,112(sp)
8000691e:	7a36                	flw	fs4,108(sp)
80006920:	7aa6                	flw	fs5,104(sp)
80006922:	7b16                	flw	fs6,100(sp)
80006924:	7b86                	flw	fs7,96(sp)
80006926:	6109                	addi	sp,sp,128
80006928:	72c0206f          	j	80009054 <__riscv_restore_12>
8000692c:	854e                	mv	a0,s3
8000692e:	91aff0ef          	jal	80005a48 <__SEGGER_RTL_prin_flush>
80006932:	557d                	li	a0,-1
80006934:	b7cd                	j	80006916 <__SEGGER_RTL_vfprintf+0xd94>

Disassembly of section .segger.init.__SEGGER_init_heap:

80006936 <__SEGGER_init_heap>:
80006936:	00200537          	lui	a0,0x200
8000693a:	24850513          	addi	a0,a0,584 # 200248 <__heap_start__>

8000693e <.Lpcrel_hi1>:
8000693e:	002045b7          	lui	a1,0x204
80006942:	24858593          	addi	a1,a1,584 # 204248 <__heap_end__>
80006946:	8d89                	sub	a1,a1,a0
80006948:	a009                	j	8000694a <__SEGGER_RTL_init_heap>

Disassembly of section .text.libc.__SEGGER_RTL_init_heap:

8000694a <__SEGGER_RTL_init_heap>:
8000694a:	4621                	li	a2,8
8000694c:	00c5e963          	bltu	a1,a2,8000695e <__SEGGER_RTL_init_heap+0x14>
80006950:	01200637          	lui	a2,0x1200
80006954:	02a62a23          	sw	a0,52(a2) # 1200034 <__SEGGER_RTL_heap_globals.0>
80006958:	00052023          	sw	zero,0(a0)
8000695c:	c14c                	sw	a1,4(a0)
8000695e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_toupper:

80006960 <__SEGGER_RTL_ascii_toupper>:
80006960:	f9f50593          	addi	a1,a0,-97
80006964:	01a5b593          	sltiu	a1,a1,26
80006968:	40b005b3          	neg	a1,a1
8000696c:	9981                	andi	a1,a1,-32
8000696e:	952e                	add	a0,a0,a1
80006970:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_tolower:

80006972 <__SEGGER_RTL_ascii_tolower>:
80006972:	fbf50593          	addi	a1,a0,-65
80006976:	01a5b593          	sltiu	a1,a1,26
8000697a:	0596                	slli	a1,a1,0x5
8000697c:	8d4d                	or	a0,a0,a1
8000697e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towupper:

80006980 <__SEGGER_RTL_ascii_towupper>:
80006980:	f9f50593          	addi	a1,a0,-97
80006984:	01a5b593          	sltiu	a1,a1,26
80006988:	40b005b3          	neg	a1,a1
8000698c:	9981                	andi	a1,a1,-32
8000698e:	952e                	add	a0,a0,a1
80006990:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towlower:

80006992 <__SEGGER_RTL_ascii_towlower>:
80006992:	fbf50593          	addi	a1,a0,-65
80006996:	01a5b593          	sltiu	a1,a1,26
8000699a:	0596                	slli	a1,a1,0x5
8000699c:	8d4d                	or	a0,a0,a1
8000699e:	8082                	ret

Disassembly of section .text.pwmv2_get_default_config:

800069a0 <pwmv2_get_default_config>:
{
800069a0:	7179                	addi	sp,sp,-48
800069a2:	c62a                	sw	a0,12(sp)
    *config = (pwmv2_config_t){0};
800069a4:	47b2                	lw	a5,12(sp)
800069a6:	0007a023          	sw	zero,0(a5)
800069aa:	0007a223          	sw	zero,4(a5)
800069ae:	0007a423          	sw	zero,8(a5)
800069b2:	0007a623          	sw	zero,12(a5)
800069b6:	0007a823          	sw	zero,16(a5)
800069ba:	0007aa23          	sw	zero,20(a5)
800069be:	0007ac23          	sw	zero,24(a5)
}
800069c2:	0001                	nop
800069c4:	6145                	addi	sp,sp,48
800069c6:	8082                	ret

Disassembly of section .text.pwmv2_issue_shadow_register_lock_event:

800069c8 <pwmv2_issue_shadow_register_lock_event>:
{
800069c8:	1141                	addi	sp,sp,-16
800069ca:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
800069cc:	47b2                	lw	a5,12(sp)
800069ce:	5ff8                	lw	a4,124(a5)
800069d0:	800007b7          	lui	a5,0x80000
800069d4:	8f5d                	or	a4,a4,a5
800069d6:	47b2                	lw	a5,12(sp)
800069d8:	dff8                	sw	a4,124(a5)
}
800069da:	0001                	nop
800069dc:	0141                	addi	sp,sp,16
800069de:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

800069e0 <pwmv2_shadow_register_lock>:
{
800069e0:	1141                	addi	sp,sp,-16
800069e2:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
800069e4:	47b2                	lw	a5,12(sp)
800069e6:	5ff8                	lw	a4,124(a5)
800069e8:	800007b7          	lui	a5,0x80000
800069ec:	8f5d                	or	a4,a4,a5
800069ee:	47b2                	lw	a5,12(sp)
800069f0:	dff8                	sw	a4,124(a5)
}
800069f2:	0001                	nop
800069f4:	0141                	addi	sp,sp,16
800069f6:	8082                	ret

Disassembly of section .text.pwmv2_enable_multi_counter_sync:

800069f8 <pwmv2_enable_multi_counter_sync>:
{
800069f8:	1141                	addi	sp,sp,-16
800069fa:	c62a                	sw	a0,12(sp)
800069fc:	87ae                	mv	a5,a1
800069fe:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~(PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask));
80006a02:	47b2                	lw	a5,12(sp)
80006a04:	5407a703          	lw	a4,1344(a5) # 80000540 <__NOR_CFG_OPTION_segment_used_end__+0x130>
80006a08:	00b14783          	lbu	a5,11(sp)
80006a0c:	8bbd                	andi	a5,a5,15
80006a0e:	fff7c793          	not	a5,a5
80006a12:	8f7d                	and	a4,a4,a5
80006a14:	47b2                	lw	a5,12(sp)
80006a16:	54e7a023          	sw	a4,1344(a5)
    fencerw();
80006a1a:	0330000f          	fence	rw,rw
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask);
80006a1e:	47b2                	lw	a5,12(sp)
80006a20:	5407a703          	lw	a4,1344(a5)
80006a24:	00b14783          	lbu	a5,11(sp)
80006a28:	8bbd                	andi	a5,a5,15
80006a2a:	8f5d                	or	a4,a4,a5
80006a2c:	47b2                	lw	a5,12(sp)
80006a2e:	54e7a023          	sw	a4,1344(a5)
}
80006a32:	0001                	nop
80006a34:	0141                	addi	sp,sp,16
80006a36:	8082                	ret

Disassembly of section .text.pwmv2_start_pwm_output_sync:

80006a38 <pwmv2_start_pwm_output_sync>:
{
80006a38:	1141                	addi	sp,sp,-16
80006a3a:	c62a                	sw	a0,12(sp)
80006a3c:	87ae                	mv	a5,a1
80006a3e:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_CNT_SW_START_SET(mask);
80006a42:	47b2                	lw	a5,12(sp)
80006a44:	5407a703          	lw	a4,1344(a5)
80006a48:	00b14783          	lbu	a5,11(sp)
80006a4c:	01079693          	slli	a3,a5,0x10
80006a50:	000f07b7          	lui	a5,0xf0
80006a54:	8ff5                	and	a5,a5,a3
80006a56:	8f5d                	or	a4,a4,a5
80006a58:	47b2                	lw	a5,12(sp)
80006a5a:	54e7a023          	sw	a4,1344(a5) # f0540 <__AXI_SRAM_segment_size__+0x70540>
}
80006a5e:	0001                	nop
80006a60:	0141                	addi	sp,sp,16
80006a62:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

80006a64 <pwmv2_set_shadow_val>:
{
80006a64:	1141                	addi	sp,sp,-16
80006a66:	c62a                	sw	a0,12(sp)
80006a68:	87ae                	mv	a5,a1
80006a6a:	c232                	sw	a2,4(sp)
80006a6c:	00f105a3          	sb	a5,11(sp)
80006a70:	87b6                	mv	a5,a3
80006a72:	00f10523          	sb	a5,10(sp)
80006a76:	87ba                	mv	a5,a4
80006a78:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
80006a7c:	4792                	lw	a5,4(sp)
80006a7e:	00879713          	slli	a4,a5,0x8
80006a82:	00914783          	lbu	a5,9(sp)
80006a86:	079e                	slli	a5,a5,0x7
80006a88:	00f766b3          	or	a3,a4,a5
80006a8c:	00a14703          	lbu	a4,10(sp)
80006a90:	00b14783          	lbu	a5,11(sp)
80006a94:	8f55                	or	a4,a4,a3
80006a96:	46b2                	lw	a3,12(sp)
80006a98:	078a                	slli	a5,a5,0x2
80006a9a:	97b6                	add	a5,a5,a3
80006a9c:	c798                	sw	a4,8(a5)
}
80006a9e:	0001                	nop
80006aa0:	0141                	addi	sp,sp,16
80006aa2:	8082                	ret

Disassembly of section .text.pwmv2_set_reload_update_time:

80006aa4 <pwmv2_set_reload_update_time>:
{
80006aa4:	1141                	addi	sp,sp,-16
80006aa6:	c62a                	sw	a0,12(sp)
80006aa8:	87ae                	mv	a5,a1
80006aaa:	8732                	mv	a4,a2
80006aac:	00f105a3          	sb	a5,11(sp)
80006ab0:	87ba                	mv	a5,a4
80006ab2:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG0 = (pwm_x->CNT[counter].CFG0 & ~(PWMV2_CNT_CFG0_RLD_UPDATE_TIME_MASK)) | PWMV2_CNT_CFG0_RLD_UPDATE_TIME_SET(update);
80006ab6:	00b14783          	lbu	a5,11(sp)
80006aba:	4732                	lw	a4,12(sp)
80006abc:	05078793          	addi	a5,a5,80
80006ac0:	0792                	slli	a5,a5,0x4
80006ac2:	97ba                	add	a5,a5,a4
80006ac4:	439c                	lw	a5,0(a5)
80006ac6:	cff7f693          	andi	a3,a5,-769
80006aca:	00a14783          	lbu	a5,10(sp)
80006ace:	07a2                	slli	a5,a5,0x8
80006ad0:	3007f713          	andi	a4,a5,768
80006ad4:	00b14783          	lbu	a5,11(sp)
80006ad8:	8f55                	or	a4,a4,a3
80006ada:	46b2                	lw	a3,12(sp)
80006adc:	05078793          	addi	a5,a5,80
80006ae0:	0792                	slli	a5,a5,0x4
80006ae2:	97b6                	add	a5,a5,a3
80006ae4:	c398                	sw	a4,0(a5)
}
80006ae6:	0001                	nop
80006ae8:	0141                	addi	sp,sp,16
80006aea:	8082                	ret

Disassembly of section .text.pwmv2_reset_counter:

80006aec <pwmv2_reset_counter>:
{
80006aec:	1141                	addi	sp,sp,-16
80006aee:	c62a                	sw	a0,12(sp)
80006af0:	87ae                	mv	a5,a1
80006af2:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_SET((1 << counter));
80006af6:	47b2                	lw	a5,12(sp)
80006af8:	5407a703          	lw	a4,1344(a5)
80006afc:	00b14783          	lbu	a5,11(sp)
80006b00:	4685                	li	a3,1
80006b02:	00f697b3          	sll	a5,a3,a5
80006b06:	00879693          	slli	a3,a5,0x8
80006b0a:	6785                	lui	a5,0x1
80006b0c:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
80006b10:	8ff5                	and	a5,a5,a3
80006b12:	8f5d                	or	a4,a4,a5
80006b14:	47b2                	lw	a5,12(sp)
80006b16:	54e7a023          	sw	a4,1344(a5)
}
80006b1a:	0001                	nop
80006b1c:	0141                	addi	sp,sp,16
80006b1e:	8082                	ret

Disassembly of section .text.hpm_adc_init_default_config:

80006b20 <hpm_adc_init_default_config>:
 *
 * @param[out] config A pointer to the configuration struct of "adc_config_t".
 *
 */
static inline void hpm_adc_init_default_config(adc_config_t *config)
{
80006b20:	1101                	addi	sp,sp,-32
80006b22:	ce06                	sw	ra,28(sp)
80006b24:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006b26:	47b2                	lw	a5,12(sp)
80006b28:	0007c703          	lbu	a4,0(a5)
80006b2c:	4785                	li	a5,1
80006b2e:	00f70d63          	beq	a4,a5,80006b48 <.L25>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_get_default_config(&config->config.adc12);
#endif
    } else if (config->module == adc_module_adc16) {
80006b32:	47b2                	lw	a5,12(sp)
80006b34:	0007c703          	lbu	a4,0(a5)
80006b38:	4789                	li	a5,2
80006b3a:	00f71763          	bne	a4,a5,80006b48 <.L25>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_get_default_config(&config->config.adc16);
80006b3e:	47b2                	lw	a5,12(sp)
80006b40:	07a1                	addi	a5,a5,8
80006b42:	853e                	mv	a0,a5
80006b44:	d76fe0ef          	jal	800050ba <adc16_get_default_config>

80006b48 <.L25>:
#endif
    }
}
80006b48:	0001                	nop
80006b4a:	40f2                	lw	ra,28(sp)
80006b4c:	6105                	addi	sp,sp,32
80006b4e:	8082                	ret

Disassembly of section .text.hpm_adc_init_channel_default_config:

80006b50 <hpm_adc_init_channel_default_config>:
 *
 * @param[out] config A pointer to the configuration struct of "adc_channel_config_t".
 *
 */
static inline void hpm_adc_init_channel_default_config(adc_channel_config_t *config)
{
80006b50:	1101                	addi	sp,sp,-32
80006b52:	ce06                	sw	ra,28(sp)
80006b54:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006b56:	47b2                	lw	a5,12(sp)
80006b58:	0007c703          	lbu	a4,0(a5)
80006b5c:	4785                	li	a5,1
80006b5e:	00f70d63          	beq	a4,a5,80006b78 <.L28>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_get_channel_default_config(&config->config.adc12_ch);
#endif
    } else if (config->module == adc_module_adc16) {
80006b62:	47b2                	lw	a5,12(sp)
80006b64:	0007c703          	lbu	a4,0(a5)
80006b68:	4789                	li	a5,2
80006b6a:	00f71763          	bne	a4,a5,80006b78 <.L28>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_get_channel_default_config(&config->config.adc16_ch);
80006b6e:	47b2                	lw	a5,12(sp)
80006b70:	07a1                	addi	a5,a5,8
80006b72:	853e                	mv	a0,a5
80006b74:	385010ef          	jal	800086f8 <adc16_get_channel_default_config>

80006b78 <.L28>:
#endif
    }
}
80006b78:	0001                	nop
80006b7a:	40f2                	lw	ra,28(sp)
80006b7c:	6105                	addi	sp,sp,32
80006b7e:	8082                	ret

Disassembly of section .text.hpm_adc_init:

80006b80 <hpm_adc_init>:
 * @param[in] config A pointer to the configuration struct of "adc_config_t".
 * @retval status_success Initialize an ADC instance successfully.
 * @retval status_invalid_argument Initialize an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_init(adc_config_t *config)
{
80006b80:	1101                	addi	sp,sp,-32
80006b82:	ce06                	sw	ra,28(sp)
80006b84:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006b86:	47b2                	lw	a5,12(sp)
80006b88:	0007c703          	lbu	a4,0(a5)
80006b8c:	4785                	li	a5,1
80006b8e:	00f71463          	bne	a4,a5,80006b96 <.L30>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_init(config->adc_base.adc12, &config->config.adc12);
#else
        return status_invalid_argument;
80006b92:	4789                	li	a5,2
80006b94:	a015                	j	80006bb8 <.L31>

80006b96 <.L30>:
#endif
    } else if (config->module == adc_module_adc16) {
80006b96:	47b2                	lw	a5,12(sp)
80006b98:	0007c703          	lbu	a4,0(a5)
80006b9c:	4789                	li	a5,2
80006b9e:	00f71c63          	bne	a4,a5,80006bb6 <.L32>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_init(config->adc_base.adc16, &config->config.adc16);
80006ba2:	47b2                	lw	a5,12(sp)
80006ba4:	43d8                	lw	a4,4(a5)
80006ba6:	47b2                	lw	a5,12(sp)
80006ba8:	07a1                	addi	a5,a5,8
80006baa:	85be                	mv	a1,a5
80006bac:	853a                	mv	a0,a4
80006bae:	6c3010ef          	jal	80008a70 <adc16_init>
80006bb2:	87aa                	mv	a5,a0
80006bb4:	a011                	j	80006bb8 <.L31>

80006bb6 <.L32>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80006bb6:	4789                	li	a5,2

80006bb8 <.L31>:
    }
}
80006bb8:	853e                	mv	a0,a5
80006bba:	40f2                	lw	ra,28(sp)
80006bbc:	6105                	addi	sp,sp,32
80006bbe:	8082                	ret

Disassembly of section .text.hpm_adc_channel_init:

80006bc0 <hpm_adc_channel_init>:
 * @param[in] config A pointer to the configuration struct of "adc_config_t".
 * @retval status_success Initialize an ADC instance successfully.
 * @retval status_invalid_argument Initialize an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_channel_init(adc_channel_config_t *config)
{
80006bc0:	1101                	addi	sp,sp,-32
80006bc2:	ce06                	sw	ra,28(sp)
80006bc4:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006bc6:	47b2                	lw	a5,12(sp)
80006bc8:	0007c703          	lbu	a4,0(a5)
80006bcc:	4785                	li	a5,1
80006bce:	00f71463          	bne	a4,a5,80006bd6 <.L34>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_init_channel(config->adc_base.adc12, &config->config.adc12_ch);
#else
        return status_invalid_argument;
80006bd2:	4789                	li	a5,2
80006bd4:	a015                	j	80006bf8 <.L35>

80006bd6 <.L34>:
#endif
    } else if (config->module == adc_module_adc16) {
80006bd6:	47b2                	lw	a5,12(sp)
80006bd8:	0007c703          	lbu	a4,0(a5)
80006bdc:	4789                	li	a5,2
80006bde:	00f71c63          	bne	a4,a5,80006bf6 <.L36>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_init_channel(config->adc_base.adc16, &config->config.adc16_ch);
80006be2:	47b2                	lw	a5,12(sp)
80006be4:	43d8                	lw	a4,4(a5)
80006be6:	47b2                	lw	a5,12(sp)
80006be8:	07a1                	addi	a5,a5,8
80006bea:	85be                	mv	a1,a5
80006bec:	853a                	mv	a0,a4
80006bee:	7c9010ef          	jal	80008bb6 <adc16_init_channel>
80006bf2:	87aa                	mv	a5,a0
80006bf4:	a011                	j	80006bf8 <.L35>

80006bf6 <.L36>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80006bf6:	4789                	li	a5,2

80006bf8 <.L35>:
    }
}
80006bf8:	853e                	mv	a0,a5
80006bfa:	40f2                	lw	ra,28(sp)
80006bfc:	6105                	addi	sp,sp,32
80006bfe:	8082                	ret

Disassembly of section .text.hpm_adc_set_preempt_config:

80006c00 <hpm_adc_set_preempt_config>:
 * @param[in] config a pointer to configuration struct of "adc_pmt_config_t".
 * @retval status_success Configure the preemption mode for an ADC instance successfully.
 * @retval status_invalid_argument Configure the preemption mode for an ADC instance unsuccessfully because of passing one or more invalid arguments.
 */
static inline hpm_stat_t hpm_adc_set_preempt_config(adc_pmt_config_t *config)
{
80006c00:	1101                	addi	sp,sp,-32
80006c02:	ce06                	sw	ra,28(sp)
80006c04:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80006c06:	47b2                	lw	a5,12(sp)
80006c08:	0007c703          	lbu	a4,0(a5)
80006c0c:	4785                	li	a5,1
80006c0e:	00f71463          	bne	a4,a5,80006c16 <.L38>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_set_pmt_config(config->adc_base.adc12, &config->config.adc12);
#else
        return status_invalid_argument;
80006c12:	4789                	li	a5,2
80006c14:	a015                	j	80006c38 <.L39>

80006c16 <.L38>:
#endif
    } else if (config->module == adc_module_adc16) {
80006c16:	47b2                	lw	a5,12(sp)
80006c18:	0007c703          	lbu	a4,0(a5)
80006c1c:	4789                	li	a5,2
80006c1e:	00f71c63          	bne	a4,a5,80006c36 <.L40>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_set_pmt_config(config->adc_base.adc16, &config->config.adc16);
80006c22:	47b2                	lw	a5,12(sp)
80006c24:	43d8                	lw	a4,4(a5)
80006c26:	47b2                	lw	a5,12(sp)
80006c28:	07a1                	addi	a5,a5,8
80006c2a:	85be                	mv	a1,a5
80006c2c:	853a                	mv	a0,a4
80006c2e:	034020ef          	jal	80008c62 <adc16_set_pmt_config>
80006c32:	87aa                	mv	a5,a0
80006c34:	a011                	j	80006c38 <.L39>

80006c36 <.L40>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80006c36:	4789                	li	a5,2

80006c38 <.L39>:
    }
}
80006c38:	853e                	mv	a0,a5
80006c3a:	40f2                	lw	ra,28(sp)
80006c3c:	6105                	addi	sp,sp,32
80006c3e:	8082                	ret

Disassembly of section .text.hpm_adc_init_pmt_dma:

80006c40 <hpm_adc_init_pmt_dma>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] addr The start address of DMA write operation.
 */
static inline void hpm_adc_init_pmt_dma(adc_type *ptr, uint32_t addr)
{
80006c40:	1101                	addi	sp,sp,-32
80006c42:	ce06                	sw	ra,28(sp)
80006c44:	c62a                	sw	a0,12(sp)
80006c46:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
80006c48:	47b2                	lw	a5,12(sp)
80006c4a:	0007c703          	lbu	a4,0(a5)
80006c4e:	4785                	li	a5,1
80006c50:	00f70e63          	beq	a4,a5,80006c6c <.L43>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_init_pmt_dma(ptr->adc_base.adc12, addr);
#endif
    } else if (ptr->module == adc_module_adc16) {
80006c54:	47b2                	lw	a5,12(sp)
80006c56:	0007c703          	lbu	a4,0(a5)
80006c5a:	4789                	li	a5,2
80006c5c:	00f71863          	bne	a4,a5,80006c6c <.L43>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_init_pmt_dma(ptr->adc_base.adc16, addr);
80006c60:	47b2                	lw	a5,12(sp)
80006c62:	43dc                	lw	a5,4(a5)
80006c64:	45a2                	lw	a1,8(sp)
80006c66:	853e                	mv	a0,a5
80006c68:	fe3fc0ef          	jal	80003c4a <adc16_init_pmt_dma>

80006c6c <.L43>:
#endif
    }
}
80006c6c:	0001                	nop
80006c6e:	40f2                	lw	ra,28(sp)
80006c70:	6105                	addi	sp,sp,32
80006c72:	8082                	ret

Disassembly of section .text.qei_init:

80006c74 <qei_init>:
{
80006c74:	1101                	addi	sp,sp,-32
80006c76:	ce06                	sw	ra,28(sp)
    qeiv2_mode_config_t mode_config = {0};
80006c78:	c002                	sw	zero,0(sp)
80006c7a:	c202                	sw	zero,4(sp)
80006c7c:	c402                	sw	zero,8(sp)
80006c7e:	c602                	sw	zero,12(sp)
    init_qei_trgm_pins();
80006c80:	72d000ef          	jal	80007bac <init_qei_trgm_pins>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_a, false, qeiv2_filter_mode_delay, true, 100);
80006c84:	06400793          	li	a5,100
80006c88:	4705                	li	a4,1
80006c8a:	4695                	li	a3,5
80006c8c:	4601                	li	a2,0
80006c8e:	4581                	li	a1,0
80006c90:	f0400537          	lui	a0,0xf0400
80006c94:	ea8fe0ef          	jal	8000533c <qeiv2_config_filter>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_b, false, qeiv2_filter_mode_delay, true, 100);
80006c98:	06400793          	li	a5,100
80006c9c:	4705                	li	a4,1
80006c9e:	4695                	li	a3,5
80006ca0:	4601                	li	a2,0
80006ca2:	4585                	li	a1,1
80006ca4:	f0400537          	lui	a0,0xf0400
80006ca8:	e94fe0ef          	jal	8000533c <qeiv2_config_filter>
    mode_config.work_mode = qeiv2_work_mode_abz;
80006cac:	00010023          	sb	zero,0(sp)
    mode_config.spd_tmr_content_sel = qeiv2_spd_tmr_as_spd_tm;
80006cb0:	000100a3          	sb	zero,1(sp)
    mode_config.z_count_inc_mode = qeiv2_z_count_inc_on_phase_count_max;
80006cb4:	4785                	li	a5,1
80006cb6:	00f10123          	sb	a5,2(sp)
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
80006cba:	6785                	lui	a5,0x1
80006cbc:	fa078793          	addi	a5,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
80006cc0:	c23e                	sw	a5,4(sp)
    mode_config.z_cali_enable = false;
80006cc2:	00010423          	sb	zero,8(sp)
    mode_config.z_cali_ignore_ab = false;
80006cc6:	000104a3          	sb	zero,9(sp)
    mode_config.phcnt_idx = 0;
80006cca:	c602                	sw	zero,12(sp)
    qeiv2_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
80006ccc:	878a                	mv	a5,sp
80006cce:	85be                	mv	a1,a5
80006cd0:	f0400537          	lui	a0,0xf0400
80006cd4:	d92fe0ef          	jal	80005266 <qeiv2_config_mode>
}
80006cd8:	0001                	nop
80006cda:	40f2                	lw	ra,28(sp)
80006cdc:	6105                	addi	sp,sp,32
80006cde:	8082                	ret

Disassembly of section .text.get_motor_angle:

80006ce0 <get_motor_angle>:
{
80006ce0:	1101                	addi	sp,sp,-32
80006ce2:	ce06                	sw	ra,28(sp)
    float theta = 0;
80006ce4:	c602                	sw	zero,12(sp)
    hpm_mcl_abz_get_theta(BLDC_MOTOR_QEI_BASE, BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV,
80006ce6:	0078                	addi	a4,sp,12
80006ce8:	8d01a787          	flw	fa5,-1840(gp) # 80003168 <.LC0>
80006cec:	863a                	mv	a2,a4
80006cee:	20f78553          	fmv.s	fa0,fa5
80006cf2:	6785                	lui	a5,0x1
80006cf4:	fa078593          	addi	a1,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
80006cf8:	f0400537          	lui	a0,0xf0400
80006cfc:	efefe0ef          	jal	800053fa <hpm_mcl_abz_get_theta>
    return theta;
80006d00:	67b2                	flw	fa5,12(sp)
}
80006d02:	20f78553          	fmv.s	fa0,fa5
80006d06:	40f2                	lw	ra,28(sp)
80006d08:	6105                	addi	sp,sp,32
80006d0a:	8082                	ret

Disassembly of section .text.bdc_pwm_init:

80006d0c <bdc_pwm_init>:

/* =======================================================
 * 3. BDC PWM 初始化与占空比设置
 * ======================================================= */
void bdc_pwm_init(uint32_t freq_hz)
{
80006d0c:	7119                	addi	sp,sp,-128
80006d0e:	de86                	sw	ra,124(sp)
80006d10:	c62a                	sw	a0,12(sp)
    uint32_t bus_freq = clock_get_frequency(MOTOR_PWM_CLOCK_NAME);
80006d12:	015207b7          	lui	a5,0x1520
80006d16:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80006d1a:	23d1                	jal	800072de <clock_get_frequency>
80006d1c:	d6aa                	sw	a0,108(sp)
    motor_reload = bus_freq / freq_hz - 1;
80006d1e:	5736                	lw	a4,108(sp)
80006d20:	47b2                	lw	a5,12(sp)
80006d22:	02f757b3          	divu	a5,a4,a5
80006d26:	fff78713          	addi	a4,a5,-1
80006d2a:	012007b7          	lui	a5,0x1200
80006d2e:	00e7ae23          	sw	a4,28(a5) # 120001c <motor_reload>

    pwmv2_deinit(MOTOR_PWM);
80006d32:	f0424537          	lui	a0,0xf0424
80006d36:	514010ef          	jal	8000824a <pwmv2_deinit>

    pwmv2_cmp_config_t cmp_cfg[2] = {0};
80006d3a:	c482                	sw	zero,72(sp)
80006d3c:	c682                	sw	zero,76(sp)
80006d3e:	c882                	sw	zero,80(sp)
80006d40:	ca82                	sw	zero,84(sp)
80006d42:	cc82                	sw	zero,88(sp)
80006d44:	ce82                	sw	zero,92(sp)
80006d46:	d082                	sw	zero,96(sp)
80006d48:	d282                	sw	zero,100(sp)
    pwmv2_pair_config_t pwm_cfg = {0};
80006d4a:	c802                	sw	zero,16(sp)
80006d4c:	ca02                	sw	zero,20(sp)
80006d4e:	cc02                	sw	zero,24(sp)
80006d50:	ce02                	sw	zero,28(sp)
80006d52:	d002                	sw	zero,32(sp)
80006d54:	d202                	sw	zero,36(sp)
80006d56:	d402                	sw	zero,40(sp)
80006d58:	d602                	sw	zero,44(sp)
80006d5a:	d802                	sw	zero,48(sp)
80006d5c:	da02                	sw	zero,52(sp)
80006d5e:	dc02                	sw	zero,56(sp)
80006d60:	de02                	sw	zero,60(sp)
80006d62:	c082                	sw	zero,64(sp)
80006d64:	c282                	sw	zero,68(sp)

    // 配置比较器参数 (U相 和 V相)
    cmp_cfg[0].cmp = motor_reload; 
80006d66:	012007b7          	lui	a5,0x1200
80006d6a:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006d6e:	c4be                	sw	a5,72(sp)
    cmp_cfg[0].enable_half_cmp = false;
80006d70:	04010623          	sb	zero,76(sp)
    cmp_cfg[0].enable_hrcmp = false;
80006d74:	040106a3          	sb	zero,77(sp)
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
80006d78:	04010723          	sb	zero,78(sp)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
80006d7c:	4785                	li	a5,1
80006d7e:	04f10823          	sb	a5,80(sp)
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
80006d82:	4789                	li	a5,2
80006d84:	04f10923          	sb	a5,82(sp)
    
    cmp_cfg[1].cmp = motor_reload;
80006d88:	012007b7          	lui	a5,0x1200
80006d8c:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006d90:	ccbe                	sw	a5,88(sp)
    cmp_cfg[1].enable_half_cmp = false;
80006d92:	04010e23          	sb	zero,92(sp)
    cmp_cfg[1].enable_hrcmp = false;
80006d96:	04010ea3          	sb	zero,93(sp)
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
80006d9a:	04010f23          	sb	zero,94(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
80006d9e:	4789                	li	a5,2
80006da0:	06f10023          	sb	a5,96(sp)
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;
80006da4:	4789                	li	a5,2
80006da6:	06f10123          	sb	a5,98(sp)

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
80006daa:	081c                	addi	a5,sp,16
80006dac:	853e                	mv	a0,a5
80006dae:	3ecd                	jal	800069a0 <pwmv2_get_default_config>
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
80006db0:	081c                	addi	a5,sp,16
80006db2:	07f1                	addi	a5,a5,28
80006db4:	853e                	mv	a0,a5
80006db6:	36ed                	jal	800069a0 <pwmv2_get_default_config>
    
    pwm_cfg.pwm[0].enable_output = true;
80006db8:	4785                	li	a5,1
80006dba:	00f10823          	sb	a5,16(sp)
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
80006dbe:	4789                	li	a5,2
80006dc0:	00f10d23          	sb	a5,26(sp)
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = 100; 
80006dc4:	06400793          	li	a5,100
80006dc8:	d23e                	sw	a5,36(sp)
    
    pwm_cfg.pwm[1].enable_output = true;
80006dca:	4785                	li	a5,1
80006dcc:	02f10623          	sb	a5,44(sp)
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
80006dd0:	4789                	li	a5,2
80006dd2:	02f10b23          	sb	a5,54(sp)
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = 100; 
80006dd6:	06400793          	li	a5,100
80006dda:	c0be                	sw	a5,64(sp)

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
80006ddc:	4581                	li	a1,0
80006dde:	f0424537          	lui	a0,0xf0424
80006de2:	d87fc0ef          	jal	80003b68 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
80006de6:	4581                	li	a1,0
80006de8:	f0424537          	lui	a0,0xf0424
80006dec:	3301                	jal	80006aec <pwmv2_reset_counter>
    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_1); 
80006dee:	4585                	li	a1,1
80006df0:	f0424537          	lui	a0,0xf0424
80006df4:	d75fc0ef          	jal	80003b68 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_1);  
80006df8:	4585                	li	a1,1
80006dfa:	f0424537          	lui	a0,0xf0424
80006dfe:	31fd                	jal	80006aec <pwmv2_reset_counter>

    // 绑定 U 相 (Channel 0)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
80006e00:	00b8                	addi	a4,sp,72
80006e02:	0810                	addi	a2,sp,16
80006e04:	4789                	li	a5,2
80006e06:	4681                	li	a3,0
80006e08:	4581                	li	a1,0
80006e0a:	f0424537          	lui	a0,0xf0424
80006e0e:	67a010ef          	jal	80008488 <pwmv2_setup_waveform_in_pair>
    
    // 绑定 V 相 (Channel 2)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
80006e12:	478d                	li	a5,3
80006e14:	04f10823          	sb	a5,80(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
80006e18:	4791                	li	a5,4
80006e1a:	06f10023          	sb	a5,96(sp)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);
80006e1e:	00b8                	addi	a4,sp,72
80006e20:	0810                	addi	a2,sp,16
80006e22:	4789                	li	a5,2
80006e24:	4691                	li	a3,4
80006e26:	4589                	li	a1,2
80006e28:	f0424537          	lui	a0,0xf0424
80006e2c:	65c010ef          	jal	80008488 <pwmv2_setup_waveform_in_pair>

    // ==========================================
    // [新增]: 硬件触发 ADC 采样 (绑定到 SHADOW 9)
    // 这样 PWM 周期一开始就会发送信号给 TRGM，TRGM 唤醒 ADC
    // ==========================================
    pwmv2_select_cmp_source(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
80006e30:	46a5                	li	a3,9
80006e32:	4601                	li	a2,0
80006e34:	45c1                	li	a1,16
80006e36:	f0424537          	lui	a0,0xf0424
80006e3a:	d5dfc0ef          	jal	80003b96 <pwmv2_select_cmp_source>
    pwmv2_set_trigout_cmp_index(MOTOR_PWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP);
80006e3e:	4641                	li	a2,16
80006e40:	4581                	li	a1,0
80006e42:	f0424537          	lui	a0,0xf0424
80006e46:	c2bfc0ef          	jal	80003a70 <pwmv2_set_trigout_cmp_index>
    pwmv2_cmp_select_counter(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);
80006e4a:	4601                	li	a2,0
80006e4c:	45c1                	li	a1,16
80006e4e:	f0424537          	lui	a0,0xf0424
80006e52:	da3fc0ef          	jal	80003bf4 <pwmv2_cmp_select_counter>

    pwmv2_shadow_register_unlock(MOTOR_PWM);
80006e56:	f0424537          	lui	a0,0xf0424
80006e5a:	c01fc0ef          	jal	80003a5a <pwmv2_shadow_register_unlock>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), motor_reload, 0, false);
80006e5e:	012007b7          	lui	a5,0x1200
80006e62:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006e66:	4701                	li	a4,0
80006e68:	4681                	li	a3,0
80006e6a:	863e                	mv	a2,a5
80006e6c:	4581                	li	a1,0
80006e6e:	f0424537          	lui	a0,0xf0424
80006e72:	3ecd                	jal	80006a64 <pwmv2_set_shadow_val>
    
    // 默认占空比 0
    uint32_t zero_duty = motor_reload / 2;
80006e74:	012007b7          	lui	a5,0x1200
80006e78:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006e7c:	8385                	srli	a5,a5,0x1
80006e7e:	d4be                	sw	a5,104(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), zero_duty, 0, false); 
80006e80:	4701                	li	a4,0
80006e82:	4681                	li	a3,0
80006e84:	5626                	lw	a2,104(sp)
80006e86:	4585                	li	a1,1
80006e88:	f0424537          	lui	a0,0xf0424
80006e8c:	3ee1                	jal	80006a64 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), zero_duty, 0, false); 
80006e8e:	4701                	li	a4,0
80006e90:	4681                	li	a3,0
80006e92:	5626                	lw	a2,104(sp)
80006e94:	4589                	li	a1,2
80006e96:	f0424537          	lui	a0,0xf0424
80006e9a:	36e9                	jal	80006a64 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), zero_duty, 0, false); 
80006e9c:	4701                	li	a4,0
80006e9e:	4681                	li	a3,0
80006ea0:	5626                	lw	a2,104(sp)
80006ea2:	458d                	li	a1,3
80006ea4:	f0424537          	lui	a0,0xf0424
80006ea8:	3e75                	jal	80006a64 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), zero_duty, 0, false); 
80006eaa:	4701                	li	a4,0
80006eac:	4681                	li	a3,0
80006eae:	5626                	lw	a2,104(sp)
80006eb0:	4591                	li	a1,4
80006eb2:	f0424537          	lui	a0,0xf0424
80006eb6:	367d                	jal	80006a64 <pwmv2_set_shadow_val>
    
    // 设置 ADC 触发时刻（设为 1，即 PWM 周期起点的瞬间采样，此时无开关噪声）
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
80006eb8:	4701                	li	a4,0
80006eba:	4681                	li	a3,0
80006ebc:	4605                	li	a2,1
80006ebe:	45a5                	li	a1,9
80006ec0:	f0424537          	lui	a0,0xf0424
80006ec4:	3645                	jal	80006a64 <pwmv2_set_shadow_val>

    pwmv2_shadow_register_lock(MOTOR_PWM);
80006ec6:	f0424537          	lui	a0,0xf0424
80006eca:	3e19                	jal	800069e0 <pwmv2_shadow_register_lock>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
80006ecc:	4601                	li	a2,0
80006ece:	4581                	li	a1,0
80006ed0:	f0424537          	lui	a0,0xf0424
80006ed4:	c19fc0ef          	jal	80003aec <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_0);
80006ed8:	4581                	li	a1,0
80006eda:	f0424537          	lui	a0,0xf0424
80006ede:	c55fc0ef          	jal	80003b32 <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_0, pwm_reload_update_on_reload);
80006ee2:	4609                	li	a2,2
80006ee4:	4581                	li	a1,0
80006ee6:	f0424537          	lui	a0,0xf0424
80006eea:	3e6d                	jal	80006aa4 <pwmv2_set_reload_update_time>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
80006eec:	4601                	li	a2,0
80006eee:	4585                	li	a1,1
80006ef0:	f0424537          	lui	a0,0xf0424
80006ef4:	bf9fc0ef          	jal	80003aec <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_1);
80006ef8:	4585                	li	a1,1
80006efa:	f0424537          	lui	a0,0xf0424
80006efe:	c35fc0ef          	jal	80003b32 <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_1, pwm_reload_update_on_reload);
80006f02:	4609                	li	a2,2
80006f04:	4585                	li	a1,1
80006f06:	f0424537          	lui	a0,0xf0424
80006f0a:	3e69                	jal	80006aa4 <pwmv2_set_reload_update_time>

    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
80006f0c:	f0424537          	lui	a0,0xf0424
80006f10:	3c65                	jal	800069c8 <pwmv2_issue_shadow_register_lock_event>
    
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
80006f12:	4581                	li	a1,0
80006f14:	f0424537          	lui	a0,0xf0424
80006f18:	b9ffc0ef          	jal	80003ab6 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
80006f1c:	4585                	li	a1,1
80006f1e:	f0424537          	lui	a0,0xf0424
80006f22:	b95fc0ef          	jal	80003ab6 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
80006f26:	4589                	li	a1,2
80006f28:	f0424537          	lui	a0,0xf0424
80006f2c:	b8bfc0ef          	jal	80003ab6 <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
80006f30:	458d                	li	a1,3
80006f32:	f0424537          	lui	a0,0xf0424
80006f36:	b81fc0ef          	jal	80003ab6 <pwmv2_disable_software_force>

    // 同步启动 Counter 0 和 Counter 1
    pwmv2_enable_multi_counter_sync(MOTOR_PWM, 0x03);
80006f3a:	458d                	li	a1,3
80006f3c:	f0424537          	lui	a0,0xf0424
80006f40:	3c65                	jal	800069f8 <pwmv2_enable_multi_counter_sync>
    pwmv2_start_pwm_output_sync(MOTOR_PWM, 0x03);
80006f42:	458d                	li	a1,3
80006f44:	f0424537          	lui	a0,0xf0424
80006f48:	3cc5                	jal	80006a38 <pwmv2_start_pwm_output_sync>
}
80006f4a:	0001                	nop
80006f4c:	50f6                	lw	ra,124(sp)
80006f4e:	6109                	addi	sp,sp,128
80006f50:	8082                	ret

Disassembly of section .text.bdc_set_duty:

80006f52 <bdc_set_duty>:

void bdc_set_duty(float duty_percent)
{
80006f52:	7139                	addi	sp,sp,-64
80006f54:	de06                	sw	ra,60(sp)
80006f56:	e62a                	fsw	fa0,12(sp)
    uint32_t duty_val, turn_on, turn_off;
    
    // 【关键修改】：定义绝对关断参数，确保下管常通（死死接地 0V）
    uint32_t turn_on_zero  = motor_reload + 1; 
80006f58:	012007b7          	lui	a5,0x1200
80006f5c:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006f60:	0785                	addi	a5,a5,1
80006f62:	d63e                	sw	a5,44(sp)
    uint32_t turn_off_zero = 0;
80006f64:	d402                	sw	zero,40(sp)

    if (duty_percent > 100.0f) duty_percent = 100.0f;
80006f66:	6732                	flw	fa4,12(sp)
80006f68:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC3>
80006f6c:	a0e797d3          	flt.s	a5,fa5,fa4
80006f70:	e391                	bnez	a5,80006f74 <.L69>
80006f72:	a021                	j	80006f7a <.L62>

80006f74 <.L69>:
80006f74:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC3>
80006f78:	e63e                	fsw	fa5,12(sp)

80006f7a <.L62>:
    if (duty_percent < -100.0f) duty_percent = -100.0f;
80006f7a:	6732                	flw	fa4,12(sp)
80006f7c:	8d81a787          	flw	fa5,-1832(gp) # 80003170 <.LC4>
80006f80:	a0f717d3          	flt.s	a5,fa4,fa5
80006f84:	e391                	bnez	a5,80006f88 <.L70>
80006f86:	a021                	j	80006f8e <.L64>

80006f88 <.L70>:
80006f88:	8d81a787          	flw	fa5,-1832(gp) # 80003170 <.LC4>
80006f8c:	e63e                	fsw	fa5,12(sp)

80006f8e <.L64>:

    pwmv2_shadow_register_unlock(MOTOR_PWM);
80006f8e:	f0424537          	lui	a0,0xf0424
80006f92:	ac9fc0ef          	jal	80003a5a <pwmv2_shadow_register_unlock>

    if (duty_percent >= 0.0f) {
80006f96:	67b2                	flw	fa5,12(sp)
80006f98:	f0000753          	fmv.w.x	fa4,zero
80006f9c:	a0f707d3          	fle.s	a5,fa4,fa5
80006fa0:	e391                	bnez	a5,80006fa4 <.L71>
80006fa2:	a8bd                	j	80007020 <.L72>

80006fa4 <.L71>:
        duty_val = (uint32_t)((motor_reload * duty_percent) / 100.0f);
80006fa4:	012007b7          	lui	a5,0x1200
80006fa8:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80006fac:	d017f753          	fcvt.s.wu	fa4,a5
80006fb0:	67b2                	flw	fa5,12(sp)
80006fb2:	10f77753          	fmul.s	fa4,fa4,fa5
80006fb6:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC3>
80006fba:	18f777d3          	fdiv.s	fa5,fa4,fa5
80006fbe:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80006fc2:	d23e                	sw	a5,36(sp)
        turn_on  = (motor_reload - duty_val) / 2;
80006fc4:	012007b7          	lui	a5,0x1200
80006fc8:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
80006fcc:	5792                	lw	a5,36(sp)
80006fce:	40f707b3          	sub	a5,a4,a5
80006fd2:	8385                	srli	a5,a5,0x1
80006fd4:	d03e                	sw	a5,32(sp)
        turn_off = (motor_reload + duty_val) / 2;
80006fd6:	012007b7          	lui	a5,0x1200
80006fda:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
80006fde:	5792                	lw	a5,36(sp)
80006fe0:	97ba                	add	a5,a5,a4
80006fe2:	8385                	srli	a5,a5,0x1
80006fe4:	ce3e                	sw	a5,28(sp)

        // U 相正常输出 PWM
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on, 0, false);
80006fe6:	4701                	li	a4,0
80006fe8:	4681                	li	a3,0
80006fea:	5602                	lw	a2,32(sp)
80006fec:	4585                	li	a1,1
80006fee:	f0424537          	lui	a0,0xf0424
80006ff2:	3c8d                	jal	80006a64 <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off, 0, false);
80006ff4:	4701                	li	a4,0
80006ff6:	4681                	li	a3,0
80006ff8:	4672                	lw	a2,28(sp)
80006ffa:	4589                	li	a1,2
80006ffc:	f0424537          	lui	a0,0xf0424
80007000:	3495                	jal	80006a64 <pwmv2_set_shadow_val>
        
        // 【关键修改】：V 相强行接地，下管常通 (0V)
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false);
80007002:	4701                	li	a4,0
80007004:	4681                	li	a3,0
80007006:	5632                	lw	a2,44(sp)
80007008:	458d                	li	a1,3
8000700a:	f0424537          	lui	a0,0xf0424
8000700e:	3c99                	jal	80006a64 <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false);
80007010:	4701                	li	a4,0
80007012:	4681                	li	a3,0
80007014:	5622                	lw	a2,40(sp)
80007016:	4591                	li	a1,4
80007018:	f0424537          	lui	a0,0xf0424
8000701c:	34a1                	jal	80006a64 <pwmv2_set_shadow_val>
8000701e:	a041                	j	8000709e <.L68>

80007020 <.L72>:
    } else {
        duty_val = (uint32_t)((motor_reload * (-duty_percent)) / 100.0f);
80007020:	012007b7          	lui	a5,0x1200
80007024:	01c7a783          	lw	a5,28(a5) # 120001c <motor_reload>
80007028:	d017f753          	fcvt.s.wu	fa4,a5
8000702c:	67b2                	flw	fa5,12(sp)
8000702e:	20f797d3          	fneg.s	fa5,fa5
80007032:	10f77753          	fmul.s	fa4,fa4,fa5
80007036:	8d41a787          	flw	fa5,-1836(gp) # 8000316c <.LC3>
8000703a:	18f777d3          	fdiv.s	fa5,fa4,fa5
8000703e:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80007042:	d23e                	sw	a5,36(sp)
        turn_on  = (motor_reload - duty_val) / 2;
80007044:	012007b7          	lui	a5,0x1200
80007048:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
8000704c:	5792                	lw	a5,36(sp)
8000704e:	40f707b3          	sub	a5,a4,a5
80007052:	8385                	srli	a5,a5,0x1
80007054:	d03e                	sw	a5,32(sp)
        turn_off = (motor_reload + duty_val) / 2;
80007056:	012007b7          	lui	a5,0x1200
8000705a:	01c7a703          	lw	a4,28(a5) # 120001c <motor_reload>
8000705e:	5792                	lw	a5,36(sp)
80007060:	97ba                	add	a5,a5,a4
80007062:	8385                	srli	a5,a5,0x1
80007064:	ce3e                	sw	a5,28(sp)

        // 【关键修改】：U 相强行接地，下管常通 (0V)
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false);
80007066:	4701                	li	a4,0
80007068:	4681                	li	a3,0
8000706a:	5632                	lw	a2,44(sp)
8000706c:	4585                	li	a1,1
8000706e:	f0424537          	lui	a0,0xf0424
80007072:	3acd                	jal	80006a64 <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false);
80007074:	4701                	li	a4,0
80007076:	4681                	li	a3,0
80007078:	5622                	lw	a2,40(sp)
8000707a:	4589                	li	a1,2
8000707c:	f0424537          	lui	a0,0xf0424
80007080:	32d5                	jal	80006a64 <pwmv2_set_shadow_val>
        
        // V 相正常输出 PWM
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on, 0, false);
80007082:	4701                	li	a4,0
80007084:	4681                	li	a3,0
80007086:	5602                	lw	a2,32(sp)
80007088:	458d                	li	a1,3
8000708a:	f0424537          	lui	a0,0xf0424
8000708e:	3ad9                	jal	80006a64 <pwmv2_set_shadow_val>
        pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off, 0, false);
80007090:	4701                	li	a4,0
80007092:	4681                	li	a3,0
80007094:	4672                	lw	a2,28(sp)
80007096:	4591                	li	a1,4
80007098:	f0424537          	lui	a0,0xf0424
8000709c:	32e1                	jal	80006a64 <pwmv2_set_shadow_val>

8000709e <.L68>:
    }

    pwmv2_shadow_register_lock(MOTOR_PWM);
8000709e:	f0424537          	lui	a0,0xf0424
800070a2:	3a3d                	jal	800069e0 <pwmv2_shadow_register_lock>
    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
800070a4:	f0424537          	lui	a0,0xf0424
800070a8:	3205                	jal	800069c8 <pwmv2_issue_shadow_register_lock_event>
}
800070aa:	0001                	nop
800070ac:	50f2                	lw	ra,60(sp)
800070ae:	6121                	addi	sp,sp,64
800070b0:	8082                	ret

Disassembly of section .text.main:

800070b2 <main>:
float BOC_angle;
int main(void)
{
800070b2:	1141                	addi	sp,sp,-16
800070b4:	c606                	sw	ra,12(sp)
    board_init();
800070b6:	05d000ef          	jal	80007912 <board_init>
    init_pwm_pins(MOTOR_PWM); 
800070ba:	f0424537          	lui	a0,0xf0424
800070be:	301000ef          	jal	80007bbe <init_pwm_pins>
    init_adc_bldc_pins();
800070c2:	2d19                	jal	800076d8 <init_adc_bldc_pins>
    adc_init();
800070c4:	c23fc0ef          	jal	80003ce6 <adc_init>
    qei_init();
800070c8:	3675                	jal	80006c74 <qei_init>
    bdc_pwm_init(20000);
800070ca:	6795                	lui	a5,0x5
800070cc:	e2078513          	addi	a0,a5,-480 # 4e20 <__HEAPSIZE__+0xe20>
800070d0:	3935                	jal	80006d0c <bdc_pwm_init>
    motor_adc_midpoint();
800070d2:	d13fc0ef          	jal	80003de4 <motor_adc_midpoint>

800070d6 <.L74>:

    while (1) {
        bdc_set_duty(-30.0f);
800070d6:	8dc1a787          	flw	fa5,-1828(gp) # 80003174 <.LC5>
800070da:	20f78553          	fmv.s	fa0,fa5
800070de:	3d95                	jal	80006f52 <bdc_set_duty>
        BOC_angle = get_motor_angle();
800070e0:	3101                	jal	80006ce0 <get_motor_angle>
800070e2:	20a507d3          	fmv.s	fa5,fa0
800070e6:	012007b7          	lui	a5,0x1200
800070ea:	02f7a827          	fsw	fa5,48(a5) # 1200030 <BOC_angle>
        printf("%f\n ",BOC_angle);
800070ee:	012007b7          	lui	a5,0x1200
800070f2:	0307a787          	flw	fa5,48(a5) # 1200030 <BOC_angle>
800070f6:	20f78553          	fmv.s	fa0,fa5
800070fa:	cc8fe0ef          	jal	800055c2 <__extendsfdf2>
800070fe:	872a                	mv	a4,a0
80007100:	87ae                	mv	a5,a1
80007102:	863a                	mv	a2,a4
80007104:	86be                	mv	a3,a5
80007106:	8c818513          	addi	a0,gp,-1848 # 80003160 <.LC6>
8000710a:	a4dfe0ef          	jal	80005b56 <printf>
               
        board_delay_ms(100); 
8000710e:	06400513          	li	a0,100
80007112:	01d000ef          	jal	8000792e <board_delay_ms>
        bdc_set_duty(-30.0f);
80007116:	b7c1                	j	800070d6 <.L74>

Disassembly of section .text.reset_handler:

80007118 <reset_handler>:
        ;
    }
}

__attribute__((weak)) void reset_handler(void)
{
80007118:	1141                	addi	sp,sp,-16
8000711a:	c606                	sw	ra,12(sp)
    fencei();
8000711c:	0000100f          	fence.i

    /* Call platform specific hardware initialization */
    system_init();
80007120:	e3bfc0ef          	jal	80003f5a <system_init>

    /* Entry function */
    MAIN_ENTRY();
80007124:	3779                	jal	800070b2 <main>
}
80007126:	0001                	nop
80007128:	40b2                	lw	ra,12(sp)
8000712a:	0141                	addi	sp,sp,16
8000712c:	8082                	ret

Disassembly of section .text._init:

8000712e <_init>:
__attribute__((weak)) void *__dso_handle = (void *) &__dso_handle;
#endif

__attribute__((weak)) void _init(void)
{
}
8000712e:	0001                	nop
80007130:	8082                	ret

Disassembly of section .text.mchtmr_isr:

80007132 <mchtmr_isr>:
}
80007132:	0001                	nop
80007134:	8082                	ret

Disassembly of section .text.swi_isr:

80007136 <swi_isr>:
}
80007136:	0001                	nop
80007138:	8082                	ret

Disassembly of section .text.exception_handler:

8000713a <exception_handler>:

__attribute__((weak)) long exception_handler(long cause, long epc)
{
8000713a:	1141                	addi	sp,sp,-16
8000713c:	c62a                	sw	a0,12(sp)
8000713e:	c42e                	sw	a1,8(sp)
    switch (cause) {
80007140:	4732                	lw	a4,12(sp)
80007142:	47bd                	li	a5,15
80007144:	00e7ea63          	bltu	a5,a4,80007158 <.L23>
80007148:	47b2                	lw	a5,12(sp)
8000714a:	00279713          	slli	a4,a5,0x2
8000714e:	8e018793          	addi	a5,gp,-1824 # 80003178 <.L7>
80007152:	97ba                	add	a5,a5,a4
80007154:	439c                	lw	a5,0(a5)
80007156:	8782                	jr	a5

80007158 <.L23>:
    case MCAUSE_LOAD_PAGE_FAULT:
        break;
    case MCAUSE_STORE_AMO_PAGE_FAULT:
        break;
    default:
        break;
80007158:	0001                	nop
    }
    /* Unhandled Trap */
    return epc;
8000715a:	47a2                	lw	a5,8(sp)
}
8000715c:	853e                	mv	a0,a5
8000715e:	0141                	addi	sp,sp,16
80007160:	8082                	ret

Disassembly of section .text.enable_plic_feature:

80007162 <enable_plic_feature>:
{
80007162:	1141                	addi	sp,sp,-16
    uint32_t plic_feature = 0;
80007164:	c602                	sw	zero,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_VECTORED_MODE;
80007166:	47b2                	lw	a5,12(sp)
80007168:	0027e793          	ori	a5,a5,2
8000716c:	c63e                	sw	a5,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_PREEMPTIVE_PRIORITY_IRQ;
8000716e:	47b2                	lw	a5,12(sp)
80007170:	0017e793          	ori	a5,a5,1
80007174:	c63e                	sw	a5,12(sp)
80007176:	e40007b7          	lui	a5,0xe4000
8000717a:	c43e                	sw	a5,8(sp)
8000717c:	47b2                	lw	a5,12(sp)
8000717e:	c23e                	sw	a5,4(sp)

80007180 <.LBB14>:
    *(volatile uint32_t *)(base + HPM_PLIC_FEATURE_OFFSET) = feature;
80007180:	47a2                	lw	a5,8(sp)
80007182:	4712                	lw	a4,4(sp)
80007184:	c398                	sw	a4,0(a5)
}
80007186:	0001                	nop

80007188 <.LBE14>:
}
80007188:	0001                	nop
8000718a:	0141                	addi	sp,sp,16
8000718c:	8082                	ret

Disassembly of section .text.sysctl_clock_target_is_busy:

8000718e <sysctl_clock_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] clock target clock
 * @return true if target clock is busy
 */
static inline bool sysctl_clock_target_is_busy(SYSCTL_Type *ptr, uint32_t clock)
{
8000718e:	1141                	addi	sp,sp,-16
80007190:	c62a                	sw	a0,12(sp)
80007192:	c42e                	sw	a1,8(sp)
    return ptr->CLOCK[clock] & SYSCTL_CLOCK_LOC_BUSY_MASK;
80007194:	4732                	lw	a4,12(sp)
80007196:	47a2                	lw	a5,8(sp)
80007198:	60078793          	addi	a5,a5,1536 # e4000600 <__FLASH_segment_end__+0x63000600>
8000719c:	078a                	slli	a5,a5,0x2
8000719e:	97ba                	add	a5,a5,a4
800071a0:	4398                	lw	a4,0(a5)
800071a2:	400007b7          	lui	a5,0x40000
800071a6:	8ff9                	and	a5,a5,a4
800071a8:	00f037b3          	snez	a5,a5
800071ac:	0ff7f793          	zext.b	a5,a5
}
800071b0:	853e                	mv	a0,a5
800071b2:	0141                	addi	sp,sp,16
800071b4:	8082                	ret

Disassembly of section .text.sysctl_enable_group_resource:

800071b6 <sysctl_enable_group_resource>:
{
800071b6:	7179                	addi	sp,sp,-48
800071b8:	d606                	sw	ra,44(sp)
800071ba:	c62a                	sw	a0,12(sp)
800071bc:	87ae                	mv	a5,a1
800071be:	8736                	mv	a4,a3
800071c0:	00f105a3          	sb	a5,11(sp)
800071c4:	87b2                	mv	a5,a2
800071c6:	00f11423          	sh	a5,8(sp)
800071ca:	87ba                	mv	a5,a4
800071cc:	00f10523          	sb	a5,10(sp)
    if (linkable_resource < sysctl_resource_linkable_start) {
800071d0:	00815703          	lhu	a4,8(sp)
800071d4:	0ff00793          	li	a5,255
800071d8:	00e7e463          	bltu	a5,a4,800071e0 <.L59>
        return status_invalid_argument;
800071dc:	4789                	li	a5,2
800071de:	a8e5                	j	800072d6 <.L60>

800071e0 <.L59>:
    index = (linkable_resource - sysctl_resource_linkable_start) / 32;
800071e0:	00815783          	lhu	a5,8(sp)
800071e4:	f0078793          	addi	a5,a5,-256 # 3fffff00 <_extram_size+0x3dffff00>
800071e8:	41f7d713          	srai	a4,a5,0x1f
800071ec:	8b7d                	andi	a4,a4,31
800071ee:	97ba                	add	a5,a5,a4
800071f0:	8795                	srai	a5,a5,0x5
800071f2:	ce3e                	sw	a5,28(sp)
    offset = (linkable_resource - sysctl_resource_linkable_start) % 32;
800071f4:	00815783          	lhu	a5,8(sp)
800071f8:	f0078713          	addi	a4,a5,-256
800071fc:	41f75793          	srai	a5,a4,0x1f
80007200:	83ed                	srli	a5,a5,0x1b
80007202:	973e                	add	a4,a4,a5
80007204:	8b7d                	andi	a4,a4,31
80007206:	40f707b3          	sub	a5,a4,a5
8000720a:	cc3e                	sw	a5,24(sp)
    switch (group) {
8000720c:	00b14783          	lbu	a5,11(sp)
80007210:	c789                	beqz	a5,8000721a <.L61>
80007212:	4705                	li	a4,1
80007214:	04e78f63          	beq	a5,a4,80007272 <.L62>
80007218:	a84d                	j	800072ca <.L73>

8000721a <.L61>:
        ptr->GROUP0[index].VALUE = (ptr->GROUP0[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
8000721a:	4732                	lw	a4,12(sp)
8000721c:	47f2                	lw	a5,28(sp)
8000721e:	08078793          	addi	a5,a5,128
80007222:	0792                	slli	a5,a5,0x4
80007224:	97ba                	add	a5,a5,a4
80007226:	4398                	lw	a4,0(a5)
80007228:	47e2                	lw	a5,24(sp)
8000722a:	4685                	li	a3,1
8000722c:	00f697b3          	sll	a5,a3,a5
80007230:	fff7c793          	not	a5,a5
80007234:	8f7d                	and	a4,a4,a5
80007236:	00a14783          	lbu	a5,10(sp)
8000723a:	c791                	beqz	a5,80007246 <.L64>
8000723c:	47e2                	lw	a5,24(sp)
8000723e:	4685                	li	a3,1
80007240:	00f697b3          	sll	a5,a3,a5
80007244:	a011                	j	80007248 <.L65>

80007246 <.L64>:
80007246:	4781                	li	a5,0

80007248 <.L65>:
80007248:	8f5d                	or	a4,a4,a5
8000724a:	46b2                	lw	a3,12(sp)
8000724c:	47f2                	lw	a5,28(sp)
8000724e:	08078793          	addi	a5,a5,128
80007252:	0792                	slli	a5,a5,0x4
80007254:	97b6                	add	a5,a5,a3
80007256:	c398                	sw	a4,0(a5)
        if (enable) {
80007258:	00a14783          	lbu	a5,10(sp)
8000725c:	cbad                	beqz	a5,800072ce <.L74>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
8000725e:	0001                	nop

80007260 <.L67>:
80007260:	00815783          	lhu	a5,8(sp)
80007264:	85be                	mv	a1,a5
80007266:	4532                	lw	a0,12(sp)
80007268:	d49fc0ef          	jal	80003fb0 <sysctl_resource_target_is_busy>
8000726c:	87aa                	mv	a5,a0
8000726e:	fbed                	bnez	a5,80007260 <.L67>
        break;
80007270:	a8b9                	j	800072ce <.L74>

80007272 <.L62>:
        ptr->GROUP1[index].VALUE = (ptr->GROUP1[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
80007272:	4732                	lw	a4,12(sp)
80007274:	47f2                	lw	a5,28(sp)
80007276:	08478793          	addi	a5,a5,132
8000727a:	0792                	slli	a5,a5,0x4
8000727c:	97ba                	add	a5,a5,a4
8000727e:	4398                	lw	a4,0(a5)
80007280:	47e2                	lw	a5,24(sp)
80007282:	4685                	li	a3,1
80007284:	00f697b3          	sll	a5,a3,a5
80007288:	fff7c793          	not	a5,a5
8000728c:	8f7d                	and	a4,a4,a5
8000728e:	00a14783          	lbu	a5,10(sp)
80007292:	c791                	beqz	a5,8000729e <.L69>
80007294:	47e2                	lw	a5,24(sp)
80007296:	4685                	li	a3,1
80007298:	00f697b3          	sll	a5,a3,a5
8000729c:	a011                	j	800072a0 <.L70>

8000729e <.L69>:
8000729e:	4781                	li	a5,0

800072a0 <.L70>:
800072a0:	8f5d                	or	a4,a4,a5
800072a2:	46b2                	lw	a3,12(sp)
800072a4:	47f2                	lw	a5,28(sp)
800072a6:	08478793          	addi	a5,a5,132
800072aa:	0792                	slli	a5,a5,0x4
800072ac:	97b6                	add	a5,a5,a3
800072ae:	c398                	sw	a4,0(a5)
        if (enable) {
800072b0:	00a14783          	lbu	a5,10(sp)
800072b4:	cf99                	beqz	a5,800072d2 <.L75>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
800072b6:	0001                	nop

800072b8 <.L72>:
800072b8:	00815783          	lhu	a5,8(sp)
800072bc:	85be                	mv	a1,a5
800072be:	4532                	lw	a0,12(sp)
800072c0:	cf1fc0ef          	jal	80003fb0 <sysctl_resource_target_is_busy>
800072c4:	87aa                	mv	a5,a0
800072c6:	fbed                	bnez	a5,800072b8 <.L72>
        break;
800072c8:	a029                	j	800072d2 <.L75>

800072ca <.L73>:
        return status_invalid_argument;
800072ca:	4789                	li	a5,2
800072cc:	a029                	j	800072d6 <.L60>

800072ce <.L74>:
        break;
800072ce:	0001                	nop
800072d0:	a011                	j	800072d4 <.L68>

800072d2 <.L75>:
        break;
800072d2:	0001                	nop

800072d4 <.L68>:
    return status_success;
800072d4:	4781                	li	a5,0

800072d6 <.L60>:
}
800072d6:	853e                	mv	a0,a5
800072d8:	50b2                	lw	ra,44(sp)
800072da:	6145                	addi	sp,sp,48
800072dc:	8082                	ret

Disassembly of section .text.clock_get_frequency:

800072de <clock_get_frequency>:
{
800072de:	7179                	addi	sp,sp,-48
800072e0:	d606                	sw	ra,44(sp)
800072e2:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
800072e4:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800072e6:	47b2                	lw	a5,12(sp)
800072e8:	83a1                	srli	a5,a5,0x8
800072ea:	0ff7f793          	zext.b	a5,a5
800072ee:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
800072f0:	47b2                	lw	a5,12(sp)
800072f2:	0ff7f793          	zext.b	a5,a5
800072f6:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
800072f8:	4762                	lw	a4,24(sp)
800072fa:	47b5                	li	a5,13
800072fc:	0ae7e363          	bltu	a5,a4,800073a2 <.L16>
80007300:	47e2                	lw	a5,24(sp)
80007302:	00279713          	slli	a4,a5,0x2
80007306:	93018793          	addi	a5,gp,-1744 # 800031c8 <.L18>
8000730a:	97ba                	add	a5,a5,a4
8000730c:	439c                	lw	a5,0(a5)
8000730e:	8782                	jr	a5

80007310 <.L31>:
        clk_freq = get_frequency_for_ip_in_common_group((clock_node_t) node_or_instance);
80007310:	47d2                	lw	a5,20(sp)
80007312:	0ff7f793          	zext.b	a5,a5
80007316:	853e                	mv	a0,a5
80007318:	e7ffc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
8000731c:	ce2a                	sw	a0,28(sp)
        break;
8000731e:	a061                	j	800073a6 <.L32>

80007320 <.L30>:
        clk_freq = get_frequency_for_adc(node_or_instance);
80007320:	4552                	lw	a0,20(sp)
80007322:	2079                	jal	800073b0 <.LFE150>
80007324:	ce2a                	sw	a0,28(sp)
        break;
80007326:	a041                	j	800073a6 <.L32>

80007328 <.L29>:
        clk_freq = get_frequency_for_i2s(node_or_instance);
80007328:	4552                	lw	a0,20(sp)
8000732a:	ed9fc0ef          	jal	80004202 <get_frequency_for_i2s>
8000732e:	ce2a                	sw	a0,28(sp)
        break;
80007330:	a89d                	j	800073a6 <.L32>

80007332 <.L28>:
        clk_freq = get_frequency_for_ewdg(node_or_instance);
80007332:	4552                	lw	a0,20(sp)
80007334:	2231                	jal	80007440 <get_frequency_for_ewdg>
80007336:	ce2a                	sw	a0,28(sp)
        break;
80007338:	a0bd                	j	800073a6 <.L32>

8000733a <.L21>:
        clk_freq = get_frequency_for_pewdg();
8000733a:	2a2d                	jal	80007474 <get_frequency_for_pewdg>
8000733c:	ce2a                	sw	a0,28(sp)
        break;
8000733e:	a0a5                	j	800073a6 <.L32>

80007340 <.L22>:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
80007340:	016e37b7          	lui	a5,0x16e3
80007344:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80007348:	ce3e                	sw	a5,28(sp)
        break;
8000734a:	a8b1                	j	800073a6 <.L32>

8000734c <.L27>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
8000734c:	4511                	li	a0,4
8000734e:	e49fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007352:	ce2a                	sw	a0,28(sp)
        break;
80007354:	a889                	j	800073a6 <.L32>

80007356 <.L26>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axif);
80007356:	4515                	li	a0,5
80007358:	e3ffc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
8000735c:	ce2a                	sw	a0,28(sp)
        break;
8000735e:	a0a1                	j	800073a6 <.L32>

80007360 <.L25>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axis);
80007360:	4519                	li	a0,6
80007362:	e35fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007366:	ce2a                	sw	a0,28(sp)
        break;
80007368:	a83d                	j	800073a6 <.L32>

8000736a <.L24>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axic);
8000736a:	451d                	li	a0,7
8000736c:	e2bfc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007370:	ce2a                	sw	a0,28(sp)
        break;
80007372:	a815                	j	800073a6 <.L32>

80007374 <.L23>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axin);
80007374:	4521                	li	a0,8
80007376:	e21fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
8000737a:	ce2a                	sw	a0,28(sp)
        break;
8000737c:	a02d                	j	800073a6 <.L32>

8000737e <.L20>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu0);
8000737e:	4501                	li	a0,0
80007380:	e17fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007384:	ce2a                	sw	a0,28(sp)
        break;
80007386:	a005                	j	800073a6 <.L32>

80007388 <.L19>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu1);
80007388:	4509                	li	a0,2
8000738a:	e0dfc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
8000738e:	ce2a                	sw	a0,28(sp)
        break;
80007390:	a819                	j	800073a6 <.L32>

80007392 <.L17>:
        clk_freq = get_frequency_for_source((clock_source_t) node_or_instance);
80007392:	47d2                	lw	a5,20(sp)
80007394:	0ff7f793          	zext.b	a5,a5
80007398:	853e                	mv	a0,a5
8000739a:	d4ffc0ef          	jal	800040e8 <get_frequency_for_source>
8000739e:	ce2a                	sw	a0,28(sp)
        break;
800073a0:	a019                	j	800073a6 <.L32>

800073a2 <.L16>:
        clk_freq = 0UL;
800073a2:	ce02                	sw	zero,28(sp)
        break;
800073a4:	0001                	nop

800073a6 <.L32>:
    return clk_freq;
800073a6:	47f2                	lw	a5,28(sp)
}
800073a8:	853e                	mv	a0,a5
800073aa:	50b2                	lw	ra,44(sp)
800073ac:	6145                	addi	sp,sp,48
800073ae:	8082                	ret

Disassembly of section .text.get_frequency_for_adc:

800073b0 <get_frequency_for_adc>:
{
800073b0:	7179                	addi	sp,sp,-48
800073b2:	d606                	sw	ra,44(sp)
800073b4:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
800073b6:	ce02                	sw	zero,28(sp)
    bool is_mux_valid = false;
800073b8:	00010da3          	sb	zero,27(sp)
    clock_node_t node = clock_node_end;
800073bc:	04f00793          	li	a5,79
800073c0:	00f10d23          	sb	a5,26(sp)
    if (instance < ADC_INSTANCE_NUM) {
800073c4:	4732                	lw	a4,12(sp)
800073c6:	478d                	li	a5,3
800073c8:	02e7ec63          	bltu	a5,a4,80007400 <.L51>

800073cc <.LBB7>:
        uint32_t mux_in_reg = SYSCTL_ADCCLK_MUX_GET(HPM_SYSCTL->ADCCLK[instance]);
800073cc:	f4000737          	lui	a4,0xf4000
800073d0:	47b2                	lw	a5,12(sp)
800073d2:	70078793          	addi	a5,a5,1792
800073d6:	078a                	slli	a5,a5,0x2
800073d8:	97ba                	add	a5,a5,a4
800073da:	439c                	lw	a5,0(a5)
800073dc:	83a1                	srli	a5,a5,0x8
800073de:	8b85                	andi	a5,a5,1
800073e0:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg < ARRAY_SIZE(s_adc_clk_mux_node)) {
800073e2:	4752                	lw	a4,20(sp)
800073e4:	4785                	li	a5,1
800073e6:	00e7ed63          	bltu	a5,a4,80007400 <.L51>
            node = s_adc_clk_mux_node[mux_in_reg];
800073ea:	c5818713          	addi	a4,gp,-936 # 800034f0 <s_adc_clk_mux_node>
800073ee:	47d2                	lw	a5,20(sp)
800073f0:	97ba                	add	a5,a5,a4
800073f2:	0007c783          	lbu	a5,0(a5)
800073f6:	00f10d23          	sb	a5,26(sp)
            is_mux_valid = true;
800073fa:	4785                	li	a5,1
800073fc:	00f10da3          	sb	a5,27(sp)

80007400 <.L51>:
    if (is_mux_valid) {
80007400:	01b14783          	lbu	a5,27(sp)
80007404:	cb8d                	beqz	a5,80007436 <.L52>
        if (node == clock_node_ahb0) {
80007406:	01a14703          	lbu	a4,26(sp)
8000740a:	4791                	li	a5,4
8000740c:	00f71763          	bne	a4,a5,8000741a <.L53>
            clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007410:	4511                	li	a0,4
80007412:	d85fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007416:	ce2a                	sw	a0,28(sp)
80007418:	a839                	j	80007436 <.L52>

8000741a <.L53>:
            node += instance;
8000741a:	47b2                	lw	a5,12(sp)
8000741c:	0ff7f793          	zext.b	a5,a5
80007420:	01a14703          	lbu	a4,26(sp)
80007424:	97ba                	add	a5,a5,a4
80007426:	00f10d23          	sb	a5,26(sp)
            clk_freq = get_frequency_for_ip_in_common_group(node);
8000742a:	01a14783          	lbu	a5,26(sp)
8000742e:	853e                	mv	a0,a5
80007430:	d67fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007434:	ce2a                	sw	a0,28(sp)

80007436 <.L52>:
    return clk_freq;
80007436:	47f2                	lw	a5,28(sp)
}
80007438:	853e                	mv	a0,a5
8000743a:	50b2                	lw	ra,44(sp)
8000743c:	6145                	addi	sp,sp,48
8000743e:	8082                	ret

Disassembly of section .text.get_frequency_for_ewdg:

80007440 <get_frequency_for_ewdg>:
{
80007440:	7179                	addi	sp,sp,-48
80007442:	d606                	sw	ra,44(sp)
80007444:	c62a                	sw	a0,12(sp)
    if (EWDG_CTRL0_CLK_SEL_GET(s_wdgs[instance]->CTRL0) == 0) {
80007446:	92018713          	addi	a4,gp,-1760 # 800031b8 <s_wdgs>
8000744a:	47b2                	lw	a5,12(sp)
8000744c:	078a                	slli	a5,a5,0x2
8000744e:	97ba                	add	a5,a5,a4
80007450:	439c                	lw	a5,0(a5)
80007452:	4398                	lw	a4,0(a5)
80007454:	200007b7          	lui	a5,0x20000
80007458:	8ff9                	and	a5,a5,a4
8000745a:	e791                	bnez	a5,80007466 <.L62>
        freq_in_hz = get_frequency_for_ip_in_common_group(clock_node_ahb0);
8000745c:	4511                	li	a0,4
8000745e:	d39fc0ef          	jal	80004196 <get_frequency_for_ip_in_common_group>
80007462:	ce2a                	sw	a0,28(sp)
80007464:	a019                	j	8000746a <.L63>

80007466 <.L62>:
        freq_in_hz = FREQ_32KHz;
80007466:	67a1                	lui	a5,0x8
80007468:	ce3e                	sw	a5,28(sp)

8000746a <.L63>:
    return freq_in_hz;
8000746a:	47f2                	lw	a5,28(sp)
}
8000746c:	853e                	mv	a0,a5
8000746e:	50b2                	lw	ra,44(sp)
80007470:	6145                	addi	sp,sp,48
80007472:	8082                	ret

Disassembly of section .text.get_frequency_for_pewdg:

80007474 <get_frequency_for_pewdg>:
{
80007474:	1141                	addi	sp,sp,-16
    if (EWDG_CTRL0_CLK_SEL_GET(HPM_PEWDG->CTRL0) == 0) {
80007476:	f41287b7          	lui	a5,0xf4128
8000747a:	4398                	lw	a4,0(a5)
8000747c:	200007b7          	lui	a5,0x20000
80007480:	8ff9                	and	a5,a5,a4
80007482:	e799                	bnez	a5,80007490 <.L66>
        freq_in_hz = FREQ_PRESET1_OSC0_CLK0;
80007484:	016e37b7          	lui	a5,0x16e3
80007488:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000748c:	c63e                	sw	a5,12(sp)
8000748e:	a019                	j	80007494 <.L67>

80007490 <.L66>:
        freq_in_hz = FREQ_32KHz;
80007490:	67a1                	lui	a5,0x8
80007492:	c63e                	sw	a5,12(sp)

80007494 <.L67>:
    return freq_in_hz;
80007494:	47b2                	lw	a5,12(sp)
}
80007496:	853e                	mv	a0,a5
80007498:	0141                	addi	sp,sp,16
8000749a:	8082                	ret

Disassembly of section .text.clock_set_source_divider:

8000749c <clock_set_source_divider>:
{
8000749c:	7179                	addi	sp,sp,-48
8000749e:	d606                	sw	ra,44(sp)
800074a0:	c62a                	sw	a0,12(sp)
800074a2:	87ae                	mv	a5,a1
800074a4:	c232                	sw	a2,4(sp)
800074a6:	00f105a3          	sb	a5,11(sp)
    hpm_stat_t status = status_success;
800074aa:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
800074ac:	47b2                	lw	a5,12(sp)
800074ae:	83a1                	srli	a5,a5,0x8
800074b0:	0ff7f793          	zext.b	a5,a5
800074b4:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
800074b6:	47b2                	lw	a5,12(sp)
800074b8:	0ff7f793          	zext.b	a5,a5
800074bc:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
800074be:	4762                	lw	a4,24(sp)
800074c0:	47b5                	li	a5,13
800074c2:	0ae7e563          	bltu	a5,a4,8000756c <.L129>
800074c6:	47e2                	lw	a5,24(sp)
800074c8:	00279713          	slli	a4,a5,0x2
800074cc:	98818793          	addi	a5,gp,-1656 # 80003220 <.L131>
800074d0:	97ba                	add	a5,a5,a4
800074d2:	439c                	lw	a5,0(a5)
800074d4:	8782                	jr	a5

800074d6 <.L140>:
        if ((div < 1U) || (div > 256U)) {
800074d6:	4792                	lw	a5,4(sp)
800074d8:	c791                	beqz	a5,800074e4 <.L141>
800074da:	4712                	lw	a4,4(sp)
800074dc:	10000793          	li	a5,256
800074e0:	00e7f763          	bgeu	a5,a4,800074ee <.L142>

800074e4 <.L141>:
            status = status_clk_div_invalid;
800074e4:	6795                	lui	a5,0x5
800074e6:	5f078793          	addi	a5,a5,1520 # 55f0 <__HEAPSIZE__+0x15f0>
800074ea:	ce3e                	sw	a5,28(sp)
        break;
800074ec:	a069                	j	80007576 <.L144>

800074ee <.L142>:
            clock_source_t source = GET_CLOCK_SOURCE_FROM_CLK_SRC(src);
800074ee:	00b14783          	lbu	a5,11(sp)
800074f2:	8bbd                	andi	a5,a5,15
800074f4:	00f109a3          	sb	a5,19(sp)
            sysctl_config_clock(HPM_SYSCTL, (clock_node_t) node_or_instance, source, div);
800074f8:	47d2                	lw	a5,20(sp)
800074fa:	0ff7f793          	zext.b	a5,a5
800074fe:	01314703          	lbu	a4,19(sp)
80007502:	4692                	lw	a3,4(sp)
80007504:	863a                	mv	a2,a4
80007506:	85be                	mv	a1,a5
80007508:	f4000537          	lui	a0,0xf4000
8000750c:	acffc0ef          	jal	80003fda <sysctl_config_clock>

80007510 <.LBE12>:
        break;
80007510:	a09d                	j	80007576 <.L144>

80007512 <.L130>:
        status = status_clk_operation_unsupported;
80007512:	6795                	lui	a5,0x5
80007514:	5f378793          	addi	a5,a5,1523 # 55f3 <__HEAPSIZE__+0x15f3>
80007518:	ce3e                	sw	a5,28(sp)
        break;
8000751a:	a8b1                	j	80007576 <.L144>

8000751c <.L134>:
        status = status_clk_fixed;
8000751c:	6795                	lui	a5,0x5
8000751e:	5fb78793          	addi	a5,a5,1531 # 55fb <__HEAPSIZE__+0x15fb>
80007522:	ce3e                	sw	a5,28(sp)
        break;
80007524:	a889                	j	80007576 <.L144>

80007526 <.L139>:
        status = status_clk_shared_ahb;
80007526:	6795                	lui	a5,0x5
80007528:	5f478793          	addi	a5,a5,1524 # 55f4 <__HEAPSIZE__+0x15f4>
8000752c:	ce3e                	sw	a5,28(sp)
        break;
8000752e:	a0a1                	j	80007576 <.L144>

80007530 <.L138>:
        status = status_clk_shared_axif;
80007530:	6795                	lui	a5,0x5
80007532:	5f578793          	addi	a5,a5,1525 # 55f5 <__HEAPSIZE__+0x15f5>
80007536:	ce3e                	sw	a5,28(sp)
        break;
80007538:	a83d                	j	80007576 <.L144>

8000753a <.L137>:
        status = status_clk_shared_axis;
8000753a:	6795                	lui	a5,0x5
8000753c:	5f678793          	addi	a5,a5,1526 # 55f6 <__HEAPSIZE__+0x15f6>
80007540:	ce3e                	sw	a5,28(sp)
        break;
80007542:	a815                	j	80007576 <.L144>

80007544 <.L136>:
        status = status_clk_shared_axic;
80007544:	6795                	lui	a5,0x5
80007546:	5f778793          	addi	a5,a5,1527 # 55f7 <__HEAPSIZE__+0x15f7>
8000754a:	ce3e                	sw	a5,28(sp)
        break;
8000754c:	a02d                	j	80007576 <.L144>

8000754e <.L135>:
        status = status_clk_shared_axin;
8000754e:	6795                	lui	a5,0x5
80007550:	5f878793          	addi	a5,a5,1528 # 55f8 <__HEAPSIZE__+0x15f8>
80007554:	ce3e                	sw	a5,28(sp)
        break;
80007556:	a005                	j	80007576 <.L144>

80007558 <.L133>:
        status = status_clk_shared_cpu0;
80007558:	6795                	lui	a5,0x5
8000755a:	5f978793          	addi	a5,a5,1529 # 55f9 <__HEAPSIZE__+0x15f9>
8000755e:	ce3e                	sw	a5,28(sp)
        break;
80007560:	a819                	j	80007576 <.L144>

80007562 <.L132>:
        status = status_clk_shared_cpu1;
80007562:	6795                	lui	a5,0x5
80007564:	5fa78793          	addi	a5,a5,1530 # 55fa <__HEAPSIZE__+0x15fa>
80007568:	ce3e                	sw	a5,28(sp)
        break;
8000756a:	a031                	j	80007576 <.L144>

8000756c <.L129>:
        status = status_clk_src_invalid;
8000756c:	6795                	lui	a5,0x5
8000756e:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
80007572:	ce3e                	sw	a5,28(sp)
        break;
80007574:	0001                	nop

80007576 <.L144>:
    return status;
80007576:	47f2                	lw	a5,28(sp)
}
80007578:	853e                	mv	a0,a5
8000757a:	50b2                	lw	ra,44(sp)
8000757c:	6145                	addi	sp,sp,48
8000757e:	8082                	ret

Disassembly of section .text.clock_connect_group_to_cpu:

80007580 <clock_connect_group_to_cpu>:
{
80007580:	1141                	addi	sp,sp,-16
80007582:	c62a                	sw	a0,12(sp)
80007584:	c42e                	sw	a1,8(sp)
    if (cpu < 2U) {
80007586:	4722                	lw	a4,8(sp)
80007588:	4785                	li	a5,1
8000758a:	00e7ee63          	bltu	a5,a4,800075a6 <.L164>
        HPM_SYSCTL->AFFILIATE[cpu].SET = (1UL << group);
8000758e:	f40006b7          	lui	a3,0xf4000
80007592:	47b2                	lw	a5,12(sp)
80007594:	4705                	li	a4,1
80007596:	00f71733          	sll	a4,a4,a5
8000759a:	47a2                	lw	a5,8(sp)
8000759c:	09078793          	addi	a5,a5,144
800075a0:	0792                	slli	a5,a5,0x4
800075a2:	97b6                	add	a5,a5,a3
800075a4:	c3d8                	sw	a4,4(a5)

800075a6 <.L164>:
}
800075a6:	0001                	nop
800075a8:	0141                	addi	sp,sp,16
800075aa:	8082                	ret

Disassembly of section .text.clock_get_core_clock_ticks_per_ms:

800075ac <clock_get_core_clock_ticks_per_ms>:
{
800075ac:	1141                	addi	sp,sp,-16
800075ae:	c606                	sw	ra,12(sp)
    if (hpm_core_clock == 0U) {
800075b0:	012007b7          	lui	a5,0x1200
800075b4:	0207a783          	lw	a5,32(a5) # 1200020 <hpm_core_clock>
800075b8:	e399                	bnez	a5,800075be <.L172>
        clock_update_core_clock();
800075ba:	e07fc0ef          	jal	800043c0 <clock_update_core_clock>

800075be <.L172>:
    return (hpm_core_clock + FREQ_1KHz - 1U) / FREQ_1KHz;
800075be:	012007b7          	lui	a5,0x1200
800075c2:	0207a783          	lw	a5,32(a5) # 1200020 <hpm_core_clock>
800075c6:	3e778713          	addi	a4,a5,999
800075ca:	106257b7          	lui	a5,0x10625
800075ce:	dd378793          	addi	a5,a5,-557 # 10624dd3 <_extram_size+0xe624dd3>
800075d2:	02f737b3          	mulhu	a5,a4,a5
800075d6:	8399                	srli	a5,a5,0x6
}
800075d8:	853e                	mv	a0,a5
800075da:	40b2                	lw	ra,12(sp)
800075dc:	0141                	addi	sp,sp,16
800075de:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate_all:

800075e0 <l1c_dc_invalidate_all>:
{
800075e0:	1141                	addi	sp,sp,-16
800075e2:	47dd                	li	a5,23
800075e4:	00f107a3          	sb	a5,15(sp)

800075e8 <.LBB68>:
}

/* send command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_cmd(uint8_t cmd)
{
    write_csr(CSR_MCCTLCOMMAND, cmd);
800075e8:	00f14783          	lbu	a5,15(sp)
800075ec:	7cc79073          	csrw	0x7cc,a5
}
800075f0:	0001                	nop

800075f2 <.LBE68>:
}
800075f2:	0001                	nop
800075f4:	0141                	addi	sp,sp,16
800075f6:	8082                	ret

Disassembly of section .text.init_uart0_pins:

800075f8 <init_uart0_pins>:
#include "board.h"


void init_uart0_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
800075f8:	f40407b7          	lui	a5,0xf4040
800075fc:	4709                	li	a4,2
800075fe:	c398                	sw	a4,0(a5)

    HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
80007600:	f40407b7          	lui	a5,0xf4040
80007604:	4709                	li	a4,2
80007606:	c798                	sw	a4,8(a5)
}
80007608:	0001                	nop
8000760a:	8082                	ret

Disassembly of section .text.init_uart1_pins:

8000760c <init_uart1_pins>:

void init_uart1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PY07].FUNC_CTL = IOC_PY07_FUNC_CTL_UART1_TXD;
8000760c:	f4040737          	lui	a4,0xf4040
80007610:	6785                	lui	a5,0x1
80007612:	97ba                	add	a5,a5,a4
80007614:	4709                	li	a4,2
80007616:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>
    HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL = PIOC_PY07_FUNC_CTL_SOC_PY_07;
8000761a:	f4118737          	lui	a4,0xf4118
8000761e:	6785                	lui	a5,0x1
80007620:	97ba                	add	a5,a5,a4
80007622:	470d                	li	a4,3
80007624:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>

    HPM_IOC->PAD[IOC_PAD_PY06].FUNC_CTL = IOC_PY06_FUNC_CTL_UART1_RXD;
80007628:	f4040737          	lui	a4,0xf4040
8000762c:	6785                	lui	a5,0x1
8000762e:	97ba                	add	a5,a5,a4
80007630:	4709                	li	a4,2
80007632:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
    HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL = PIOC_PY06_FUNC_CTL_SOC_PY_06;
80007636:	f4118737          	lui	a4,0xf4118
8000763a:	6785                	lui	a5,0x1
8000763c:	97ba                	add	a5,a5,a4
8000763e:	470d                	li	a4,3
80007640:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
}
80007644:	0001                	nop
80007646:	8082                	ret

Disassembly of section .text.init_uart14_pins:

80007648 <init_uart14_pins>:

void init_uart14_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PF24].FUNC_CTL = IOC_PF24_FUNC_CTL_UART14_TXD;
80007648:	f40407b7          	lui	a5,0xf4040
8000764c:	4709                	li	a4,2
8000764e:	5ce7a023          	sw	a4,1472(a5) # f40405c0 <__AHB_SRAM_segment_end__+0x3e385c0>

    HPM_IOC->PAD[IOC_PAD_PF25].FUNC_CTL = IOC_PF25_FUNC_CTL_UART14_RXD;
80007652:	f40407b7          	lui	a5,0xf4040
80007656:	4709                	li	a4,2
80007658:	5ce7a423          	sw	a4,1480(a5) # f40405c8 <__AHB_SRAM_segment_end__+0x3e385c8>
}
8000765c:	0001                	nop
8000765e:	8082                	ret

Disassembly of section .text.init_puart_pins:

80007660 <init_puart_pins>:

void init_puart_pins(void)
{
    HPM_PIOC->PAD[IOC_PAD_PY00].FUNC_CTL = PIOC_PY00_FUNC_CTL_PURT_TXD;
80007660:	f4118737          	lui	a4,0xf4118
80007664:	6785                	lui	a5,0x1
80007666:	97ba                	add	a5,a5,a4
80007668:	4705                	li	a4,1
8000766a:	e0e7a023          	sw	a4,-512(a5) # e00 <__NOR_CFG_OPTION_segment_size__+0x200>

    HPM_PIOC->PAD[IOC_PAD_PY01].FUNC_CTL = PIOC_PY01_FUNC_CTL_PURT_RXD;
8000766e:	f4118737          	lui	a4,0xf4118
80007672:	6785                	lui	a5,0x1
80007674:	97ba                	add	a5,a5,a4
80007676:	4705                	li	a4,1
80007678:	e0e7a423          	sw	a4,-504(a5) # e08 <__NOR_CFG_OPTION_segment_size__+0x208>
}
8000767c:	0001                	nop
8000767e:	8082                	ret

Disassembly of section .text.init_pwm1_pins:

80007680 <init_pwm1_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_TRGM_P_05;
}

void init_pwm1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PE08].FUNC_CTL = IOC_PE08_FUNC_CTL_PWM1_P_0;
80007680:	f40407b7          	lui	a5,0xf4040
80007684:	4741                	li	a4,16
80007686:	44e7a023          	sw	a4,1088(a5) # f4040440 <__AHB_SRAM_segment_end__+0x3e38440>

    HPM_IOC->PAD[IOC_PAD_PE09].FUNC_CTL = IOC_PE09_FUNC_CTL_PWM1_P_1;
8000768a:	f40407b7          	lui	a5,0xf4040
8000768e:	4741                	li	a4,16
80007690:	44e7a423          	sw	a4,1096(a5) # f4040448 <__AHB_SRAM_segment_end__+0x3e38448>

    HPM_IOC->PAD[IOC_PAD_PE10].FUNC_CTL = IOC_PE10_FUNC_CTL_PWM1_P_2;
80007694:	f40407b7          	lui	a5,0xf4040
80007698:	4741                	li	a4,16
8000769a:	44e7a823          	sw	a4,1104(a5) # f4040450 <__AHB_SRAM_segment_end__+0x3e38450>

    HPM_IOC->PAD[IOC_PAD_PE11].FUNC_CTL = IOC_PE11_FUNC_CTL_PWM1_P_3;
8000769e:	f40407b7          	lui	a5,0xf4040
800076a2:	4741                	li	a4,16
800076a4:	44e7ac23          	sw	a4,1112(a5) # f4040458 <__AHB_SRAM_segment_end__+0x3e38458>

    HPM_IOC->PAD[IOC_PAD_PE12].FUNC_CTL = IOC_PE12_FUNC_CTL_PWM1_P_4;
800076a8:	f40407b7          	lui	a5,0xf4040
800076ac:	4741                	li	a4,16
800076ae:	46e7a023          	sw	a4,1120(a5) # f4040460 <__AHB_SRAM_segment_end__+0x3e38460>

    HPM_IOC->PAD[IOC_PAD_PE13].FUNC_CTL = IOC_PE13_FUNC_CTL_PWM1_P_5;
800076b2:	f40407b7          	lui	a5,0xf4040
800076b6:	4741                	li	a4,16
800076b8:	46e7a423          	sw	a4,1128(a5) # f4040468 <__AHB_SRAM_segment_end__+0x3e38468>
}
800076bc:	0001                	nop
800076be:	8082                	ret

Disassembly of section .text.init_qeiv2_qei0_ab_pins:

800076c0 <init_qeiv2_qei0_ab_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_QEI0_Z;
}

void init_qeiv2_qei0_ab_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PB07].FUNC_CTL = IOC_PB07_FUNC_CTL_QEI0_A;
800076c0:	f40407b7          	lui	a5,0xf4040
800076c4:	4751                	li	a4,20
800076c6:	12e7ac23          	sw	a4,312(a5) # f4040138 <__AHB_SRAM_segment_end__+0x3e38138>

    HPM_IOC->PAD[IOC_PAD_PB06].FUNC_CTL = IOC_PB06_FUNC_CTL_QEI0_B;
800076ca:	f40407b7          	lui	a5,0xf4040
800076ce:	4751                	li	a4,20
800076d0:	12e7a823          	sw	a4,304(a5) # f4040130 <__AHB_SRAM_segment_end__+0x3e38130>
}
800076d4:	0001                	nop
800076d6:	8082                	ret

Disassembly of section .text.init_adc_bldc_pins:

800076d8 <init_adc_bldc_pins>:
}

void init_adc_bldc_pins(void)
{
    /* ADC_IU: ADC0.14 / ADC1.14 */
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076d8:	f40407b7          	lui	a5,0xf4040
800076dc:	10000713          	li	a4,256
800076e0:	52e7a823          	sw	a4,1328(a5) # f4040530 <__AHB_SRAM_segment_end__+0x3e38530>

    /* ADC_IV: ADC0.10 / ADC1.10 */
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076e4:	f40407b7          	lui	a5,0xf4040
800076e8:	10000713          	li	a4,256
800076ec:	54e7a023          	sw	a4,1344(a5) # f4040540 <__AHB_SRAM_segment_end__+0x3e38540>

    /* ADC_IW: ADC2.11 / ADC3.11 */
    HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076f0:	f40407b7          	lui	a5,0xf4040
800076f4:	10000713          	li	a4,256
800076f8:	58e7ac23          	sw	a4,1432(a5) # f4040598 <__AHB_SRAM_segment_end__+0x3e38598>

    /* ADC_A: ADC0.1 / ADC1.1 */
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
800076fc:	f40407b7          	lui	a5,0xf4040
80007700:	10000713          	li	a4,256
80007704:	54e7a823          	sw	a4,1360(a5) # f4040550 <__AHB_SRAM_segment_end__+0x3e38550>

    /* ADC_B: ADC0.15 / ADC1.15 */
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007708:	f40407b7          	lui	a5,0xf4040
8000770c:	10000713          	li	a4,256
80007710:	52e7ac23          	sw	a4,1336(a5) # f4040538 <__AHB_SRAM_segment_end__+0x3e38538>

    /* ADC_C: ADC2.00 / ADC3.00 */
    HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007714:	f40407b7          	lui	a5,0xf4040
80007718:	10000713          	li	a4,256
8000771c:	5ce7ac23          	sw	a4,1496(a5) # f40405d8 <__AHB_SRAM_segment_end__+0x3e385d8>

    /* ADC_D: ADC2.03 / ADC3.03 */
    HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007720:	f40407b7          	lui	a5,0xf4040
80007724:	10000713          	li	a4,256
80007728:	5ae7a023          	sw	a4,1440(a5) # f40405a0 <__AHB_SRAM_segment_end__+0x3e385a0>
}
8000772c:	0001                	nop
8000772e:	8082                	ret

Disassembly of section .text.gptmr_check_status:

80007730 <gptmr_check_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline bool gptmr_check_status(GPTMR_Type *ptr, uint32_t mask)
{
80007730:	1141                	addi	sp,sp,-16
80007732:	c62a                	sw	a0,12(sp)
80007734:	c42e                	sw	a1,8(sp)
    return (ptr->SR & mask) == mask;
80007736:	47b2                	lw	a5,12(sp)
80007738:	2007a703          	lw	a4,512(a5)
8000773c:	47a2                	lw	a5,8(sp)
8000773e:	8ff9                	and	a5,a5,a4
80007740:	4722                	lw	a4,8(sp)
80007742:	40f707b3          	sub	a5,a4,a5
80007746:	0017b793          	seqz	a5,a5
8000774a:	0ff7f793          	zext.b	a5,a5
}
8000774e:	853e                	mv	a0,a5
80007750:	0141                	addi	sp,sp,16
80007752:	8082                	ret

Disassembly of section .text.gptmr_clear_status:

80007754 <gptmr_clear_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline void gptmr_clear_status(GPTMR_Type *ptr, uint32_t mask)
{
80007754:	1141                	addi	sp,sp,-16
80007756:	c62a                	sw	a0,12(sp)
80007758:	c42e                	sw	a1,8(sp)
    ptr->SR = mask;
8000775a:	47b2                	lw	a5,12(sp)
8000775c:	4722                	lw	a4,8(sp)
8000775e:	20e7a023          	sw	a4,512(a5)
}
80007762:	0001                	nop
80007764:	0141                	addi	sp,sp,16
80007766:	8082                	ret

Disassembly of section .text.board_init_console:

80007768 <board_init_console>:
{
80007768:	1101                	addi	sp,sp,-32
8000776a:	ce06                	sw	ra,28(sp)
    init_uart_pins((UART_Type *) BOARD_CONSOLE_UART_BASE);
8000776c:	f0040537          	lui	a0,0xf0040
80007770:	2ee5                	jal	80007b68 <init_uart_pins>
    clock_add_to_group(BOARD_CONSOLE_UART_CLK_NAME, 0);
80007772:	4581                	li	a1,0
80007774:	012107b7          	lui	a5,0x1210
80007778:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xffb9>
8000777c:	b79fc0ef          	jal	800042f4 <clock_add_to_group>
    cfg.type = BOARD_CONSOLE_TYPE;
80007780:	c002                	sw	zero,0(sp)
    cfg.base = (uint32_t) BOARD_CONSOLE_UART_BASE;
80007782:	f00407b7          	lui	a5,0xf0040
80007786:	c23e                	sw	a5,4(sp)
    cfg.src_freq_in_hz = clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME);
80007788:	012107b7          	lui	a5,0x1210
8000778c:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xffb9>
80007790:	36b9                	jal	800072de <clock_get_frequency>
80007792:	87aa                	mv	a5,a0
80007794:	c43e                	sw	a5,8(sp)
    cfg.baudrate = BOARD_CONSOLE_UART_BAUDRATE;
80007796:	67f1                	lui	a5,0x1c
80007798:	20078793          	addi	a5,a5,512 # 1c200 <__AHB_SRAM_segment_size__+0x14200>
8000779c:	c63e                	sw	a5,12(sp)
    if (status_success != console_init(&cfg)) {
8000779e:	878a                	mv	a5,sp
800077a0:	853e                	mv	a0,a5
800077a2:	720010ef          	jal	80008ec2 <console_init>
800077a6:	87aa                	mv	a5,a0
800077a8:	c391                	beqz	a5,800077ac <.L48>

800077aa <.L47>:
        while (1) {
800077aa:	a001                	j	800077aa <.L47>

800077ac <.L48>:
}
800077ac:	0001                	nop
800077ae:	40f2                	lw	ra,28(sp)
800077b0:	6105                	addi	sp,sp,32
800077b2:	8082                	ret

Disassembly of section .text.board_print_clock_freq:

800077b4 <board_print_clock_freq>:
{
800077b4:	1141                	addi	sp,sp,-16
800077b6:	c606                	sw	ra,12(sp)
    printf("==============================\n");
800077b8:	c6c18513          	addi	a0,gp,-916 # 80003504 <.LC0>
800077bc:	b9afe0ef          	jal	80005b56 <printf>
    printf(" %s clock summary\n", BOARD_NAME);
800077c0:	c8c18593          	addi	a1,gp,-884 # 80003524 <.LC1>
800077c4:	c9818513          	addi	a0,gp,-872 # 80003530 <.LC2>
800077c8:	b8efe0ef          	jal	80005b56 <printf>
    printf("==============================\n");
800077cc:	c6c18513          	addi	a0,gp,-916 # 80003504 <.LC0>
800077d0:	b86fe0ef          	jal	80005b56 <printf>
    printf("cpu0:\t\t %dHz\n", clock_get_frequency(clock_cpu0));
800077d4:	4501                	li	a0,0
800077d6:	3621                	jal	800072de <clock_get_frequency>
800077d8:	87aa                	mv	a5,a0
800077da:	85be                	mv	a1,a5
800077dc:	cac18513          	addi	a0,gp,-852 # 80003544 <.LC3>
800077e0:	b76fe0ef          	jal	80005b56 <printf>
    printf("cpu1:\t\t %dHz\n", clock_get_frequency(clock_cpu1));
800077e4:	000807b7          	lui	a5,0x80
800077e8:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
800077ec:	3ccd                	jal	800072de <clock_get_frequency>
800077ee:	87aa                	mv	a5,a0
800077f0:	85be                	mv	a1,a5
800077f2:	cbc18513          	addi	a0,gp,-836 # 80003554 <.LC4>
800077f6:	b60fe0ef          	jal	80005b56 <printf>
    printf("ahb:\t\t %luHz\n", clock_get_frequency(clock_ahb0));
800077fa:	010007b7          	lui	a5,0x1000
800077fe:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80007802:	3cf1                	jal	800072de <clock_get_frequency>
80007804:	87aa                	mv	a5,a0
80007806:	85be                	mv	a1,a5
80007808:	ccc18513          	addi	a0,gp,-820 # 80003564 <.LC5>
8000780c:	b4afe0ef          	jal	80005b56 <printf>
    printf("axif:\t\t %dHz\n", clock_get_frequency(clock_axif));
80007810:	77c1                	lui	a5,0xffff0
80007812:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80007816:	34e1                	jal	800072de <clock_get_frequency>
80007818:	87aa                	mv	a5,a0
8000781a:	85be                	mv	a1,a5
8000781c:	cdc18513          	addi	a0,gp,-804 # 80003574 <.LC6>
80007820:	b36fe0ef          	jal	80005b56 <printf>
    printf("axis:\t\t %dHz\n", clock_get_frequency(clock_axis));
80007824:	010107b7          	lui	a5,0x1010
80007828:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
8000782c:	3c4d                	jal	800072de <clock_get_frequency>
8000782e:	87aa                	mv	a5,a0
80007830:	85be                	mv	a1,a5
80007832:	cec18513          	addi	a0,gp,-788 # 80003584 <.LC7>
80007836:	b20fe0ef          	jal	80005b56 <printf>
    printf("axic:\t\t %dHz\n", clock_get_frequency(clock_axic));
8000783a:	010207b7          	lui	a5,0x1020
8000783e:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
80007842:	3c71                	jal	800072de <clock_get_frequency>
80007844:	87aa                	mv	a5,a0
80007846:	85be                	mv	a1,a5
80007848:	cfc18513          	addi	a0,gp,-772 # 80003594 <.LC8>
8000784c:	b0afe0ef          	jal	80005b56 <printf>
    printf("axin:\t\t %dHz\n", clock_get_frequency(clock_axin));
80007850:	010307b7          	lui	a5,0x1030
80007854:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
80007858:	3459                	jal	800072de <clock_get_frequency>
8000785a:	87aa                	mv	a5,a0
8000785c:	85be                	mv	a1,a5
8000785e:	d0c18513          	addi	a0,gp,-756 # 800035a4 <.LC9>
80007862:	af4fe0ef          	jal	80005b56 <printf>
    printf("xpi0:\t\t %dHz\n", clock_get_frequency(clock_xpi0));
80007866:	016f07b7          	lui	a5,0x16f0
8000786a:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
8000786e:	3c85                	jal	800072de <clock_get_frequency>
80007870:	87aa                	mv	a5,a0
80007872:	85be                	mv	a1,a5
80007874:	d1c18513          	addi	a0,gp,-740 # 800035b4 <.LC10>
80007878:	adefe0ef          	jal	80005b56 <printf>
    printf("femc:\t\t %luHz\n", clock_get_frequency(clock_femc));
8000787c:	017007b7          	lui	a5,0x1700
80007880:	04078513          	addi	a0,a5,64 # 1700040 <__SHARE_RAM_segment_end__+0x400040>
80007884:	3ca9                	jal	800072de <clock_get_frequency>
80007886:	87aa                	mv	a5,a0
80007888:	85be                	mv	a1,a5
8000788a:	d2c18513          	addi	a0,gp,-724 # 800035c4 <.LC11>
8000788e:	ac8fe0ef          	jal	80005b56 <printf>
    printf("mchtmr0:\t %dHz\n", clock_get_frequency(clock_mchtmr0));
80007892:	010607b7          	lui	a5,0x1060
80007896:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
8000789a:	3491                	jal	800072de <clock_get_frequency>
8000789c:	87aa                	mv	a5,a0
8000789e:	85be                	mv	a1,a5
800078a0:	d3c18513          	addi	a0,gp,-708 # 800035d4 <.LC12>
800078a4:	ab2fe0ef          	jal	80005b56 <printf>
    printf("mchtmr1:\t %dHz\n", clock_get_frequency(clock_mchtmr1));
800078a8:	010807b7          	lui	a5,0x1080
800078ac:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
800078b0:	343d                	jal	800072de <clock_get_frequency>
800078b2:	87aa                	mv	a5,a0
800078b4:	85be                	mv	a1,a5
800078b6:	d4c18513          	addi	a0,gp,-692 # 800035e4 <.LC13>
800078ba:	a9cfe0ef          	jal	80005b56 <printf>
    printf("==============================\n");
800078be:	c6c18513          	addi	a0,gp,-916 # 80003504 <.LC0>
800078c2:	a94fe0ef          	jal	80005b56 <printf>
}
800078c6:	0001                	nop
800078c8:	40b2                	lw	ra,12(sp)
800078ca:	0141                	addi	sp,sp,16
800078cc:	8082                	ret

Disassembly of section .text.board_turnoff_rgb_led:

800078ce <board_turnoff_rgb_led>:
{
800078ce:	1141                	addi	sp,sp,-16
    uint32_t pad_ctl = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(BOARD_LED_OFF_LEVEL);
800078d0:	000207b7          	lui	a5,0x20
800078d4:	c63e                	sw	a5,12(sp)
    HPM_IOC->PAD[IOC_PAD_PE14].FUNC_CTL = IOC_PE14_FUNC_CTL_GPIO_E_14;
800078d6:	f40407b7          	lui	a5,0xf4040
800078da:	4607a823          	sw	zero,1136(a5) # f4040470 <__AHB_SRAM_segment_end__+0x3e38470>
    HPM_IOC->PAD[IOC_PAD_PE15].FUNC_CTL = IOC_PE15_FUNC_CTL_GPIO_E_15;
800078de:	f40407b7          	lui	a5,0xf4040
800078e2:	4607ac23          	sw	zero,1144(a5) # f4040478 <__AHB_SRAM_segment_end__+0x3e38478>
    HPM_IOC->PAD[IOC_PAD_PE04].FUNC_CTL = IOC_PE04_FUNC_CTL_GPIO_E_04;
800078e6:	f40407b7          	lui	a5,0xf4040
800078ea:	4207a023          	sw	zero,1056(a5) # f4040420 <__AHB_SRAM_segment_end__+0x3e38420>
    HPM_IOC->PAD[IOC_PAD_PE14].PAD_CTL = pad_ctl;
800078ee:	f40407b7          	lui	a5,0xf4040
800078f2:	4732                	lw	a4,12(sp)
800078f4:	46e7aa23          	sw	a4,1140(a5) # f4040474 <__AHB_SRAM_segment_end__+0x3e38474>
    HPM_IOC->PAD[IOC_PAD_PE15].PAD_CTL = pad_ctl;
800078f8:	f40407b7          	lui	a5,0xf4040
800078fc:	4732                	lw	a4,12(sp)
800078fe:	46e7ae23          	sw	a4,1148(a5) # f404047c <__AHB_SRAM_segment_end__+0x3e3847c>
    HPM_IOC->PAD[IOC_PAD_PE04].PAD_CTL = pad_ctl;
80007902:	f40407b7          	lui	a5,0xf4040
80007906:	4732                	lw	a4,12(sp)
80007908:	42e7a223          	sw	a4,1060(a5) # f4040424 <__AHB_SRAM_segment_end__+0x3e38424>
}
8000790c:	0001                	nop
8000790e:	0141                	addi	sp,sp,16
80007910:	8082                	ret

Disassembly of section .text.board_init:

80007912 <board_init>:
{
80007912:	1141                	addi	sp,sp,-16
80007914:	c606                	sw	ra,12(sp)
    board_turnoff_rgb_led();
80007916:	3f65                	jal	800078ce <board_turnoff_rgb_led>
    board_init_clock();
80007918:	bd5fc0ef          	jal	800044ec <board_init_clock>
    board_init_console();
8000791c:	35b1                	jal	80007768 <board_init_console>
    board_init_pmp();
8000791e:	2015                	jal	80007942 <board_init_pmp>
    board_print_clock_freq();
80007920:	3d51                	jal	800077b4 <board_print_clock_freq>
    board_print_banner();
80007922:	b95fc0ef          	jal	800044b6 <board_print_banner>
}
80007926:	0001                	nop
80007928:	40b2                	lw	ra,12(sp)
8000792a:	0141                	addi	sp,sp,16
8000792c:	8082                	ret

Disassembly of section .text.board_delay_ms:

8000792e <board_delay_ms>:
{
8000792e:	1101                	addi	sp,sp,-32
80007930:	ce06                	sw	ra,28(sp)
80007932:	c62a                	sw	a0,12(sp)
    clock_cpu_delay_ms(ms);
80007934:	4532                	lw	a0,12(sp)
80007936:	9f9fc0ef          	jal	8000432e <clock_cpu_delay_ms>
}
8000793a:	0001                	nop
8000793c:	40f2                	lw	ra,28(sp)
8000793e:	6105                	addi	sp,sp,32
80007940:	8082                	ret

Disassembly of section .text.board_init_pmp:

80007942 <board_init_pmp>:
{
80007942:	712d                	addi	sp,sp,-288
80007944:	10112e23          	sw	ra,284(sp)
    pmp_entry_t pmp_entry[16] = {0};
80007948:	878a                	mv	a5,sp
8000794a:	10000713          	li	a4,256
8000794e:	863a                	mv	a2,a4
80007950:	4581                	li	a1,0
80007952:	853e                	mv	a0,a5
80007954:	2ba020ef          	jal	80009c0e <memset>
    uint8_t index = 0;
80007958:	100107a3          	sb	zero,271(sp)
    pmp_entry[index].pmp_addr = 0xFFFFFFFF;
8000795c:	10f14783          	lbu	a5,271(sp)
80007960:	0792                	slli	a5,a5,0x4
80007962:	11078793          	addi	a5,a5,272
80007966:	978a                	add	a5,a5,sp
80007968:	577d                	li	a4,-1
8000796a:	eee7aa23          	sw	a4,-268(a5)
    pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
8000796e:	10f14783          	lbu	a5,271(sp)
80007972:	0792                	slli	a5,a5,0x4
80007974:	11078793          	addi	a5,a5,272
80007978:	978a                	add	a5,a5,sp
8000797a:	477d                	li	a4,31
8000797c:	eee78823          	sb	a4,-272(a5)
    index++;
80007980:	10f14783          	lbu	a5,271(sp)
80007984:	0785                	addi	a5,a5,1
80007986:	10f107a3          	sb	a5,271(sp)
    start_addr = (uint32_t) __noncacheable_start__;
8000798a:	012807b7          	lui	a5,0x1280
8000798e:	00078793          	mv	a5,a5
80007992:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t) __noncacheable_end__;
80007996:	012c07b7          	lui	a5,0x12c0
8000799a:	00078793          	mv	a5,a5
8000799e:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
800079a2:	10412703          	lw	a4,260(sp)
800079a6:	10812783          	lw	a5,264(sp)
800079aa:	40f707b3          	sub	a5,a4,a5
800079ae:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
800079b2:	10012783          	lw	a5,256(sp)
800079b6:	cfc5                	beqz	a5,80007a6e <.L127>
        assert((length & (length - 1U)) == 0U);
800079b8:	10012783          	lw	a5,256(sp)
800079bc:	fff78713          	addi	a4,a5,-1 # 12bffff <__AXI_SRAM_segment_end__+0x3ffff>
800079c0:	10012783          	lw	a5,256(sp)
800079c4:	8ff9                	and	a5,a5,a4
800079c6:	cb89                	beqz	a5,800079d8 <.L128>
800079c8:	20500613          	li	a2,517
800079cc:	06c18593          	addi	a1,gp,108 # 80003904 <.LC21>
800079d0:	0a818513          	addi	a0,gp,168 # 80003940 <.LC22>
800079d4:	ae5fd0ef          	jal	800054b8 <__SEGGER_RTL_X_assert>

800079d8 <.L128>:
        assert((start_addr & (length - 1U)) == 0U);
800079d8:	10012783          	lw	a5,256(sp)
800079dc:	fff78713          	addi	a4,a5,-1
800079e0:	10812783          	lw	a5,264(sp)
800079e4:	8ff9                	and	a5,a5,a4
800079e6:	cb89                	beqz	a5,800079f8 <.L129>
800079e8:	20600613          	li	a2,518
800079ec:	06c18593          	addi	a1,gp,108 # 80003904 <.LC21>
800079f0:	0c818513          	addi	a0,gp,200 # 80003960 <.LC23>
800079f4:	ac5fd0ef          	jal	800054b8 <__SEGGER_RTL_X_assert>

800079f8 <.L129>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
800079f8:	10012783          	lw	a5,256(sp)
800079fc:	0017d713          	srli	a4,a5,0x1
80007a00:	10812783          	lw	a5,264(sp)
80007a04:	97ba                	add	a5,a5,a4
80007a06:	fff78713          	addi	a4,a5,-1
80007a0a:	10f14783          	lbu	a5,271(sp)
80007a0e:	8309                	srli	a4,a4,0x2
80007a10:	0792                	slli	a5,a5,0x4
80007a12:	11078793          	addi	a5,a5,272
80007a16:	978a                	add	a5,a5,sp
80007a18:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007a1c:	10f14783          	lbu	a5,271(sp)
80007a20:	0792                	slli	a5,a5,0x4
80007a22:	11078793          	addi	a5,a5,272
80007a26:	978a                	add	a5,a5,sp
80007a28:	477d                	li	a4,31
80007a2a:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80007a2e:	10012783          	lw	a5,256(sp)
80007a32:	0017d713          	srli	a4,a5,0x1
80007a36:	10812783          	lw	a5,264(sp)
80007a3a:	97ba                	add	a5,a5,a4
80007a3c:	fff78713          	addi	a4,a5,-1
80007a40:	10f14783          	lbu	a5,271(sp)
80007a44:	8309                	srli	a4,a4,0x2
80007a46:	0792                	slli	a5,a5,0x4
80007a48:	11078793          	addi	a5,a5,272
80007a4c:	978a                	add	a5,a5,sp
80007a4e:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
80007a52:	10f14783          	lbu	a5,271(sp)
80007a56:	0792                	slli	a5,a5,0x4
80007a58:	11078793          	addi	a5,a5,272
80007a5c:	978a                	add	a5,a5,sp
80007a5e:	473d                	li	a4,15
80007a60:	eee78c23          	sb	a4,-264(a5)
        index++;
80007a64:	10f14783          	lbu	a5,271(sp)
80007a68:	0785                	addi	a5,a5,1
80007a6a:	10f107a3          	sb	a5,271(sp)

80007a6e <.L127>:
    start_addr = (uint32_t)__share_mem_start__;
80007a6e:	012fc7b7          	lui	a5,0x12fc
80007a72:	00078793          	mv	a5,a5
80007a76:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t)__share_mem_end__;
80007a7a:	013007b7          	lui	a5,0x1300
80007a7e:	00078793          	mv	a5,a5
80007a82:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
80007a86:	10412703          	lw	a4,260(sp)
80007a8a:	10812783          	lw	a5,264(sp)
80007a8e:	40f707b3          	sub	a5,a4,a5
80007a92:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
80007a96:	10012783          	lw	a5,256(sp)
80007a9a:	cfc5                	beqz	a5,80007b52 <.L130>
        assert((length & (length - 1U)) == 0U);
80007a9c:	10012783          	lw	a5,256(sp)
80007aa0:	fff78713          	addi	a4,a5,-1 # 12fffff <__SHARE_RAM_segment_start__+0x3fff>
80007aa4:	10012783          	lw	a5,256(sp)
80007aa8:	8ff9                	and	a5,a5,a4
80007aaa:	cb89                	beqz	a5,80007abc <.L131>
80007aac:	21600613          	li	a2,534
80007ab0:	06c18593          	addi	a1,gp,108 # 80003904 <.LC21>
80007ab4:	0a818513          	addi	a0,gp,168 # 80003940 <.LC22>
80007ab8:	a01fd0ef          	jal	800054b8 <__SEGGER_RTL_X_assert>

80007abc <.L131>:
        assert((start_addr & (length - 1U)) == 0U);
80007abc:	10012783          	lw	a5,256(sp)
80007ac0:	fff78713          	addi	a4,a5,-1
80007ac4:	10812783          	lw	a5,264(sp)
80007ac8:	8ff9                	and	a5,a5,a4
80007aca:	cb89                	beqz	a5,80007adc <.L132>
80007acc:	21700613          	li	a2,535
80007ad0:	06c18593          	addi	a1,gp,108 # 80003904 <.LC21>
80007ad4:	0c818513          	addi	a0,gp,200 # 80003960 <.LC23>
80007ad8:	9e1fd0ef          	jal	800054b8 <__SEGGER_RTL_X_assert>

80007adc <.L132>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80007adc:	10012783          	lw	a5,256(sp)
80007ae0:	0017d713          	srli	a4,a5,0x1
80007ae4:	10812783          	lw	a5,264(sp)
80007ae8:	97ba                	add	a5,a5,a4
80007aea:	fff78713          	addi	a4,a5,-1
80007aee:	10f14783          	lbu	a5,271(sp)
80007af2:	8309                	srli	a4,a4,0x2
80007af4:	0792                	slli	a5,a5,0x4
80007af6:	11078793          	addi	a5,a5,272
80007afa:	978a                	add	a5,a5,sp
80007afc:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80007b00:	10f14783          	lbu	a5,271(sp)
80007b04:	0792                	slli	a5,a5,0x4
80007b06:	11078793          	addi	a5,a5,272
80007b0a:	978a                	add	a5,a5,sp
80007b0c:	477d                	li	a4,31
80007b0e:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80007b12:	10012783          	lw	a5,256(sp)
80007b16:	0017d713          	srli	a4,a5,0x1
80007b1a:	10812783          	lw	a5,264(sp)
80007b1e:	97ba                	add	a5,a5,a4
80007b20:	fff78713          	addi	a4,a5,-1
80007b24:	10f14783          	lbu	a5,271(sp)
80007b28:	8309                	srli	a4,a4,0x2
80007b2a:	0792                	slli	a5,a5,0x4
80007b2c:	11078793          	addi	a5,a5,272
80007b30:	978a                	add	a5,a5,sp
80007b32:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
80007b36:	10f14783          	lbu	a5,271(sp)
80007b3a:	0792                	slli	a5,a5,0x4
80007b3c:	11078793          	addi	a5,a5,272
80007b40:	978a                	add	a5,a5,sp
80007b42:	473d                	li	a4,15
80007b44:	eee78c23          	sb	a4,-264(a5)
        index++;
80007b48:	10f14783          	lbu	a5,271(sp)
80007b4c:	0785                	addi	a5,a5,1
80007b4e:	10f107a3          	sb	a5,271(sp)

80007b52 <.L130>:
    pmp_config(&pmp_entry[0], index);
80007b52:	10f14703          	lbu	a4,271(sp)
80007b56:	878a                	mv	a5,sp
80007b58:	85ba                	mv	a1,a4
80007b5a:	853e                	mv	a0,a5
80007b5c:	2b89                	jal	800080ae <pmp_config>
}
80007b5e:	0001                	nop
80007b60:	11c12083          	lw	ra,284(sp)
80007b64:	6115                	addi	sp,sp,288
80007b66:	8082                	ret

Disassembly of section .text.init_uart_pins:

80007b68 <init_uart_pins>:
    }
}
#endif

void init_uart_pins(UART_Type *ptr)
{
80007b68:	1101                	addi	sp,sp,-32
80007b6a:	ce06                	sw	ra,28(sp)
80007b6c:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_UART0) {
80007b6e:	4732                	lw	a4,12(sp)
80007b70:	f00407b7          	lui	a5,0xf0040
80007b74:	00f71463          	bne	a4,a5,80007b7c <.L252>
        init_uart0_pins();
80007b78:	3441                	jal	800075f8 <init_uart0_pins>
    } else if (ptr == HPM_PUART) {
        init_puart_pins();
    } else {
        ;
    }
}
80007b7a:	a02d                	j	80007ba4 <.L256>

80007b7c <.L252>:
    } else if (ptr == HPM_UART1) {
80007b7c:	4732                	lw	a4,12(sp)
80007b7e:	f00447b7          	lui	a5,0xf0044
80007b82:	00f71463          	bne	a4,a5,80007b8a <.L254>
        init_uart1_pins();
80007b86:	3459                	jal	8000760c <init_uart1_pins>
}
80007b88:	a831                	j	80007ba4 <.L256>

80007b8a <.L254>:
    } else if (ptr == HPM_UART14) {
80007b8a:	4732                	lw	a4,12(sp)
80007b8c:	f01987b7          	lui	a5,0xf0198
80007b90:	00f71463          	bne	a4,a5,80007b98 <.L255>
        init_uart14_pins();
80007b94:	3c55                	jal	80007648 <init_uart14_pins>
}
80007b96:	a039                	j	80007ba4 <.L256>

80007b98 <.L255>:
    } else if (ptr == HPM_PUART) {
80007b98:	4732                	lw	a4,12(sp)
80007b9a:	f41247b7          	lui	a5,0xf4124
80007b9e:	00f71363          	bne	a4,a5,80007ba4 <.L256>
        init_puart_pins();
80007ba2:	3c7d                	jal	80007660 <init_puart_pins>

80007ba4 <.L256>:
}
80007ba4:	0001                	nop
80007ba6:	40f2                	lw	ra,28(sp)
80007ba8:	6105                	addi	sp,sp,32
80007baa:	8082                	ret

Disassembly of section .text.init_qei_trgm_pins:

80007bac <init_qei_trgm_pins>:
{
    init_qeiv2_uvw_pins(BOARD_BLDC_QEIV2_BASE);
}

void init_qei_trgm_pins(void)
{
80007bac:	1141                	addi	sp,sp,-16
80007bae:	c606                	sw	ra,12(sp)
    init_qeiv2_ab_pins(BOARD_BLDC_QEIV2_BASE);
80007bb0:	f0400537          	lui	a0,0xf0400
80007bb4:	2015                	jal	80007bd8 <init_qeiv2_ab_pins>
}
80007bb6:	0001                	nop
80007bb8:	40b2                	lw	ra,12(sp)
80007bba:	0141                	addi	sp,sp,16
80007bbc:	8082                	ret

Disassembly of section .text.init_pwm_pins:

80007bbe <init_pwm_pins>:

void init_pwm_pins(PWMV2_Type *ptr)
{
80007bbe:	1101                	addi	sp,sp,-32
80007bc0:	ce06                	sw	ra,28(sp)
80007bc2:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_PWM1) {
80007bc4:	4732                	lw	a4,12(sp)
80007bc6:	f04247b7          	lui	a5,0xf0424
80007bca:	00f71363          	bne	a4,a5,80007bd0 <.L278>
        init_pwm1_pins();
80007bce:	3c4d                	jal	80007680 <init_pwm1_pins>

80007bd0 <.L278>:
    } else {
        ;
    }
}
80007bd0:	0001                	nop
80007bd2:	40f2                	lw	ra,28(sp)
80007bd4:	6105                	addi	sp,sp,32
80007bd6:	8082                	ret

Disassembly of section .text.init_qeiv2_ab_pins:

80007bd8 <init_qeiv2_ab_pins>:
        init_qeiv2_qei0_uvw_pins();
    }
}

void init_qeiv2_ab_pins(QEIV2_Type *ptr)
{
80007bd8:	1101                	addi	sp,sp,-32
80007bda:	ce06                	sw	ra,28(sp)
80007bdc:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_QEI0) {
80007bde:	4732                	lw	a4,12(sp)
80007be0:	f04007b7          	lui	a5,0xf0400
80007be4:	00f71363          	bne	a4,a5,80007bea <.L296>
        init_qeiv2_qei0_ab_pins();
80007be8:	3ce1                	jal	800076c0 <init_qeiv2_qei0_ab_pins>

80007bea <.L296>:
    }
}
80007bea:	0001                	nop
80007bec:	40f2                	lw	ra,28(sp)
80007bee:	6105                	addi	sp,sp,32
80007bf0:	8082                	ret

Disassembly of section .text.uart_modem_config:

80007bf2 <uart_modem_config>:
 *
 * @param [in] ptr UART base address
 * @param config Pointer to modem config struct
 */
static inline void uart_modem_config(UART_Type *ptr, uart_modem_config_t *config)
{
80007bf2:	1141                	addi	sp,sp,-16
80007bf4:	c62a                	sw	a0,12(sp)
80007bf6:	c42e                	sw	a1,8(sp)
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80007bf8:	47a2                	lw	a5,8(sp)
80007bfa:	0007c783          	lbu	a5,0(a5) # f0400000 <__AHB_SRAM_segment_end__+0x1f8000>
80007bfe:	0796                	slli	a5,a5,0x5
80007c00:	0207f713          	andi	a4,a5,32
        | UART_MCR_LOOP_SET(config->loop_back_en)
80007c04:	47a2                	lw	a5,8(sp)
80007c06:	0017c783          	lbu	a5,1(a5)
80007c0a:	0792                	slli	a5,a5,0x4
80007c0c:	8bc1                	andi	a5,a5,16
80007c0e:	8f5d                	or	a4,a4,a5
        | UART_MCR_RTS_SET(!config->set_rts_high);
80007c10:	47a2                	lw	a5,8(sp)
80007c12:	0027c783          	lbu	a5,2(a5)
80007c16:	0017c793          	xori	a5,a5,1
80007c1a:	0ff7f793          	zext.b	a5,a5
80007c1e:	0786                	slli	a5,a5,0x1
80007c20:	8b89                	andi	a5,a5,2
80007c22:	8f5d                	or	a4,a4,a5
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80007c24:	47b2                	lw	a5,12(sp)
80007c26:	db98                	sw	a4,48(a5)
}
80007c28:	0001                	nop
80007c2a:	0141                	addi	sp,sp,16
80007c2c:	8082                	ret

Disassembly of section .text.uart_disable_irq:

80007c2e <uart_disable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be disabled
 */
static inline void uart_disable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80007c2e:	1141                	addi	sp,sp,-16
80007c30:	c62a                	sw	a0,12(sp)
80007c32:	c42e                	sw	a1,8(sp)
    ptr->IER &= ~irq_mask;
80007c34:	47b2                	lw	a5,12(sp)
80007c36:	53d8                	lw	a4,36(a5)
80007c38:	47a2                	lw	a5,8(sp)
80007c3a:	fff7c793          	not	a5,a5
80007c3e:	8f7d                	and	a4,a4,a5
80007c40:	47b2                	lw	a5,12(sp)
80007c42:	d3d8                	sw	a4,36(a5)
}
80007c44:	0001                	nop
80007c46:	0141                	addi	sp,sp,16
80007c48:	8082                	ret

Disassembly of section .text.uart_enable_irq:

80007c4a <uart_enable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be enabled
 */
static inline void uart_enable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80007c4a:	1141                	addi	sp,sp,-16
80007c4c:	c62a                	sw	a0,12(sp)
80007c4e:	c42e                	sw	a1,8(sp)
    ptr->IER |= irq_mask;
80007c50:	47b2                	lw	a5,12(sp)
80007c52:	53d8                	lw	a4,36(a5)
80007c54:	47a2                	lw	a5,8(sp)
80007c56:	8f5d                	or	a4,a4,a5
80007c58:	47b2                	lw	a5,12(sp)
80007c5a:	d3d8                	sw	a4,36(a5)
}
80007c5c:	0001                	nop
80007c5e:	0141                	addi	sp,sp,16
80007c60:	8082                	ret

Disassembly of section .text.uart_default_config:

80007c62 <uart_default_config>:
{
80007c62:	1141                	addi	sp,sp,-16
80007c64:	c62a                	sw	a0,12(sp)
80007c66:	c42e                	sw	a1,8(sp)
    config->baudrate = 115200;
80007c68:	47a2                	lw	a5,8(sp)
80007c6a:	6771                	lui	a4,0x1c
80007c6c:	20070713          	addi	a4,a4,512 # 1c200 <__AHB_SRAM_segment_size__+0x14200>
80007c70:	c3d8                	sw	a4,4(a5)
    config->word_length = word_length_8_bits;
80007c72:	47a2                	lw	a5,8(sp)
80007c74:	470d                	li	a4,3
80007c76:	00e784a3          	sb	a4,9(a5)
    config->parity = parity_none;
80007c7a:	47a2                	lw	a5,8(sp)
80007c7c:	00078523          	sb	zero,10(a5)
    config->num_of_stop_bits = stop_bits_1;
80007c80:	47a2                	lw	a5,8(sp)
80007c82:	00078423          	sb	zero,8(a5)
    config->fifo_enable = true;
80007c86:	47a2                	lw	a5,8(sp)
80007c88:	4705                	li	a4,1
80007c8a:	00e78723          	sb	a4,14(a5)
    config->rx_fifo_level = uart_rx_fifo_trg_not_empty;
80007c8e:	47a2                	lw	a5,8(sp)
80007c90:	00078623          	sb	zero,12(a5)
    config->tx_fifo_level = uart_tx_fifo_trg_not_full;
80007c94:	47a2                	lw	a5,8(sp)
80007c96:	477d                	li	a4,31
80007c98:	00e785a3          	sb	a4,11(a5)
    config->dma_enable = false;
80007c9c:	47a2                	lw	a5,8(sp)
80007c9e:	000786a3          	sb	zero,13(a5)
    config->modem_config.auto_flow_ctrl_en = false;
80007ca2:	47a2                	lw	a5,8(sp)
80007ca4:	000787a3          	sb	zero,15(a5)
    config->modem_config.loop_back_en = false;
80007ca8:	47a2                	lw	a5,8(sp)
80007caa:	00078823          	sb	zero,16(a5)
    config->modem_config.set_rts_high = false;
80007cae:	47a2                	lw	a5,8(sp)
80007cb0:	000788a3          	sb	zero,17(a5)
    config->rxidle_config.detect_enable = false;
80007cb4:	47a2                	lw	a5,8(sp)
80007cb6:	00078923          	sb	zero,18(a5)
    config->rxidle_config.detect_irq_enable = false;
80007cba:	47a2                	lw	a5,8(sp)
80007cbc:	000789a3          	sb	zero,19(a5)
    config->rxidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80007cc0:	47a2                	lw	a5,8(sp)
80007cc2:	00078a23          	sb	zero,20(a5)
    config->rxidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80007cc6:	47a2                	lw	a5,8(sp)
80007cc8:	4729                	li	a4,10
80007cca:	00e78aa3          	sb	a4,21(a5)
    config->txidle_config.detect_enable = false;
80007cce:	47a2                	lw	a5,8(sp)
80007cd0:	00078b23          	sb	zero,22(a5)
    config->txidle_config.detect_irq_enable = false;
80007cd4:	47a2                	lw	a5,8(sp)
80007cd6:	00078ba3          	sb	zero,23(a5)
    config->txidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80007cda:	47a2                	lw	a5,8(sp)
80007cdc:	00078c23          	sb	zero,24(a5)
    config->txidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80007ce0:	47a2                	lw	a5,8(sp)
80007ce2:	4729                	li	a4,10
80007ce4:	00e78ca3          	sb	a4,25(a5)
    config->rx_enable = true;
80007ce8:	47a2                	lw	a5,8(sp)
80007cea:	4705                	li	a4,1
80007cec:	00e78d23          	sb	a4,26(a5)
}
80007cf0:	0001                	nop
80007cf2:	0141                	addi	sp,sp,16
80007cf4:	8082                	ret

Disassembly of section .text.uart_calculate_baudrate:

80007cf6 <uart_calculate_baudrate>:
{
80007cf6:	711d                	addi	sp,sp,-96
80007cf8:	ce86                	sw	ra,92(sp)
80007cfa:	cca2                	sw	s0,88(sp)
80007cfc:	caa6                	sw	s1,84(sp)
80007cfe:	c8ca                	sw	s2,80(sp)
80007d00:	c6ce                	sw	s3,76(sp)
80007d02:	c4d2                	sw	s4,72(sp)
80007d04:	c2d6                	sw	s5,68(sp)
80007d06:	c0da                	sw	s6,64(sp)
80007d08:	de5e                	sw	s7,60(sp)
80007d0a:	dc62                	sw	s8,56(sp)
80007d0c:	da66                	sw	s9,52(sp)
80007d0e:	c62a                	sw	a0,12(sp)
80007d10:	c42e                	sw	a1,8(sp)
80007d12:	c232                	sw	a2,4(sp)
80007d14:	c036                	sw	a3,0(sp)
    if ((div_out == NULL) || (!freq) || (!baudrate)
80007d16:	4692                	lw	a3,4(sp)
80007d18:	ca9d                	beqz	a3,80007d4e <.L6>
80007d1a:	46b2                	lw	a3,12(sp)
80007d1c:	ca8d                	beqz	a3,80007d4e <.L6>
80007d1e:	46a2                	lw	a3,8(sp)
80007d20:	c69d                	beqz	a3,80007d4e <.L6>
            || (baudrate < HPM_UART_MINIMUM_BAUDRATE)
80007d22:	4622                	lw	a2,8(sp)
80007d24:	0c700693          	li	a3,199
80007d28:	02c6f363          	bgeu	a3,a2,80007d4e <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MIN < baudrate * HPM_UART_OSC_MIN)
80007d2c:	46a2                	lw	a3,8(sp)
80007d2e:	068e                	slli	a3,a3,0x3
80007d30:	4632                	lw	a2,12(sp)
80007d32:	00d66e63          	bltu	a2,a3,80007d4e <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MAX > (baudrate * HPM_UART_OSC_MAX))) {
80007d36:	4632                	lw	a2,12(sp)
80007d38:	800086b7          	lui	a3,0x80008
80007d3c:	0685                	addi	a3,a3,1 # 80008001 <write_pmp_cfg+0xb>
80007d3e:	02d636b3          	mulhu	a3,a2,a3
80007d42:	00f6d613          	srli	a2,a3,0xf
80007d46:	46a2                	lw	a3,8(sp)
80007d48:	0696                	slli	a3,a3,0x5
80007d4a:	00c6f463          	bgeu	a3,a2,80007d52 <.L7>

80007d4e <.L6>:
        return 0;
80007d4e:	4781                	li	a5,0
80007d50:	a2fd                	j	80007f3e <.L8>

80007d52 <.L7>:
    tmp = ((uint64_t)freq * HPM_UART_BAUDRATE_SCALE) / baudrate;
80007d52:	46b2                	lw	a3,12(sp)
80007d54:	8736                	mv	a4,a3
80007d56:	4781                	li	a5,0
80007d58:	3e800693          	li	a3,1000
80007d5c:	02d78633          	mul	a2,a5,a3
80007d60:	4681                	li	a3,0
80007d62:	02d706b3          	mul	a3,a4,a3
80007d66:	9636                	add	a2,a2,a3
80007d68:	3e800693          	li	a3,1000
80007d6c:	02d705b3          	mul	a1,a4,a3
80007d70:	02d738b3          	mulhu	a7,a4,a3
80007d74:	882e                	mv	a6,a1
80007d76:	011607b3          	add	a5,a2,a7
80007d7a:	88be                	mv	a7,a5
80007d7c:	47a2                	lw	a5,8(sp)
80007d7e:	833e                	mv	t1,a5
80007d80:	4381                	li	t2,0
80007d82:	861a                	mv	a2,t1
80007d84:	869e                	mv	a3,t2
80007d86:	8542                	mv	a0,a6
80007d88:	85c6                	mv	a1,a7
80007d8a:	598010ef          	jal	80009322 <__udivdi3>
80007d8e:	872a                	mv	a4,a0
80007d90:	87ae                	mv	a5,a1
80007d92:	d03a                	sw	a4,32(sp)
80007d94:	d23e                	sw	a5,36(sp)
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80007d96:	47a1                	li	a5,8
80007d98:	d63e                	sw	a5,44(sp)
80007d9a:	aa61                	j	80007f32 <.L9>

80007d9c <.L21>:
        delta = 0;
80007d9c:	d402                	sw	zero,40(sp)
        div = (uint32_t)((tmp + osc * (HPM_UART_BAUDRATE_SCALE / 2)) / (osc * HPM_UART_BAUDRATE_SCALE));
80007d9e:	5732                	lw	a4,44(sp)
80007da0:	87ba                	mv	a5,a4
80007da2:	078a                	slli	a5,a5,0x2
80007da4:	97ba                	add	a5,a5,a4
80007da6:	00279713          	slli	a4,a5,0x2
80007daa:	97ba                	add	a5,a5,a4
80007dac:	00279713          	slli	a4,a5,0x2
80007db0:	97ba                	add	a5,a5,a4
80007db2:	078a                	slli	a5,a5,0x2
80007db4:	843e                	mv	s0,a5
80007db6:	4481                	li	s1,0
80007db8:	5602                	lw	a2,32(sp)
80007dba:	5692                	lw	a3,36(sp)
80007dbc:	00c40733          	add	a4,s0,a2
80007dc0:	85ba                	mv	a1,a4
80007dc2:	0085b5b3          	sltu	a1,a1,s0
80007dc6:	00d487b3          	add	a5,s1,a3
80007dca:	00f586b3          	add	a3,a1,a5
80007dce:	87b6                	mv	a5,a3
80007dd0:	853a                	mv	a0,a4
80007dd2:	85be                	mv	a1,a5
80007dd4:	5732                	lw	a4,44(sp)
80007dd6:	87ba                	mv	a5,a4
80007dd8:	078a                	slli	a5,a5,0x2
80007dda:	97ba                	add	a5,a5,a4
80007ddc:	00279713          	slli	a4,a5,0x2
80007de0:	97ba                	add	a5,a5,a4
80007de2:	00279713          	slli	a4,a5,0x2
80007de6:	97ba                	add	a5,a5,a4
80007de8:	078e                	slli	a5,a5,0x3
80007dea:	8b3e                	mv	s6,a5
80007dec:	4b81                	li	s7,0
80007dee:	865a                	mv	a2,s6
80007df0:	86de                	mv	a3,s7
80007df2:	530010ef          	jal	80009322 <__udivdi3>
80007df6:	872a                	mv	a4,a0
80007df8:	87ae                	mv	a5,a1
80007dfa:	ce3a                	sw	a4,28(sp)
        if (div < HPM_UART_BAUDRATE_DIV_MIN || div > HPM_UART_BAUDRATE_DIV_MAX) {
80007dfc:	47f2                	lw	a5,28(sp)
80007dfe:	12078463          	beqz	a5,80007f26 <.L24>
80007e02:	4772                	lw	a4,28(sp)
80007e04:	67c1                	lui	a5,0x10
80007e06:	12f77063          	bgeu	a4,a5,80007f26 <.L24>
        if ((div * osc * HPM_UART_BAUDRATE_SCALE) > tmp) {
80007e0a:	4772                	lw	a4,28(sp)
80007e0c:	57b2                	lw	a5,44(sp)
80007e0e:	02f70733          	mul	a4,a4,a5
80007e12:	87ba                	mv	a5,a4
80007e14:	078a                	slli	a5,a5,0x2
80007e16:	97ba                	add	a5,a5,a4
80007e18:	00279713          	slli	a4,a5,0x2
80007e1c:	97ba                	add	a5,a5,a4
80007e1e:	00279713          	slli	a4,a5,0x2
80007e22:	97ba                	add	a5,a5,a4
80007e24:	078e                	slli	a5,a5,0x3
80007e26:	893e                	mv	s2,a5
80007e28:	4981                	li	s3,0
80007e2a:	5792                	lw	a5,36(sp)
80007e2c:	874e                	mv	a4,s3
80007e2e:	00e7ea63          	bltu	a5,a4,80007e42 <.L22>
80007e32:	5792                	lw	a5,36(sp)
80007e34:	874e                	mv	a4,s3
80007e36:	02e79a63          	bne	a5,a4,80007e6a <.L13>
80007e3a:	5782                	lw	a5,32(sp)
80007e3c:	874a                	mv	a4,s2
80007e3e:	02e7f663          	bgeu	a5,a4,80007e6a <.L13>

80007e42 <.L22>:
            delta = (uint32_t)((div * osc * HPM_UART_BAUDRATE_SCALE) - tmp);
80007e42:	4772                	lw	a4,28(sp)
80007e44:	57b2                	lw	a5,44(sp)
80007e46:	02f70733          	mul	a4,a4,a5
80007e4a:	87ba                	mv	a5,a4
80007e4c:	078a                	slli	a5,a5,0x2
80007e4e:	97ba                	add	a5,a5,a4
80007e50:	00279713          	slli	a4,a5,0x2
80007e54:	97ba                	add	a5,a5,a4
80007e56:	00279713          	slli	a4,a5,0x2
80007e5a:	97ba                	add	a5,a5,a4
80007e5c:	078e                	slli	a5,a5,0x3
80007e5e:	873e                	mv	a4,a5
80007e60:	5782                	lw	a5,32(sp)
80007e62:	40f707b3          	sub	a5,a4,a5
80007e66:	d43e                	sw	a5,40(sp)
80007e68:	a8b9                	j	80007ec6 <.L15>

80007e6a <.L13>:
        } else if ((div * osc * HPM_UART_BAUDRATE_SCALE) < tmp) {
80007e6a:	4772                	lw	a4,28(sp)
80007e6c:	57b2                	lw	a5,44(sp)
80007e6e:	02f70733          	mul	a4,a4,a5
80007e72:	87ba                	mv	a5,a4
80007e74:	078a                	slli	a5,a5,0x2
80007e76:	97ba                	add	a5,a5,a4
80007e78:	00279713          	slli	a4,a5,0x2
80007e7c:	97ba                	add	a5,a5,a4
80007e7e:	00279713          	slli	a4,a5,0x2
80007e82:	97ba                	add	a5,a5,a4
80007e84:	078e                	slli	a5,a5,0x3
80007e86:	8a3e                	mv	s4,a5
80007e88:	4a81                	li	s5,0
80007e8a:	5792                	lw	a5,36(sp)
80007e8c:	8756                	mv	a4,s5
80007e8e:	00f76a63          	bltu	a4,a5,80007ea2 <.L23>
80007e92:	5792                	lw	a5,36(sp)
80007e94:	8756                	mv	a4,s5
80007e96:	02e79863          	bne	a5,a4,80007ec6 <.L15>
80007e9a:	5782                	lw	a5,32(sp)
80007e9c:	8752                	mv	a4,s4
80007e9e:	02f77463          	bgeu	a4,a5,80007ec6 <.L15>

80007ea2 <.L23>:
            delta = (uint32_t)(tmp - (div * osc * HPM_UART_BAUDRATE_SCALE));
80007ea2:	5682                	lw	a3,32(sp)
80007ea4:	4772                	lw	a4,28(sp)
80007ea6:	57b2                	lw	a5,44(sp)
80007ea8:	02f70733          	mul	a4,a4,a5
80007eac:	87ba                	mv	a5,a4
80007eae:	078a                	slli	a5,a5,0x2
80007eb0:	97ba                	add	a5,a5,a4
80007eb2:	00279713          	slli	a4,a5,0x2
80007eb6:	97ba                	add	a5,a5,a4
80007eb8:	00279713          	slli	a4,a5,0x2
80007ebc:	97ba                	add	a5,a5,a4
80007ebe:	078e                	slli	a5,a5,0x3
80007ec0:	40f687b3          	sub	a5,a3,a5
80007ec4:	d43e                	sw	a5,40(sp)

80007ec6 <.L15>:
        if (delta && (((delta * 100) / tmp) > HPM_UART_BAUDRATE_TOLERANCE)) {
80007ec6:	57a2                	lw	a5,40(sp)
80007ec8:	cb95                	beqz	a5,80007efc <.L17>
80007eca:	5722                	lw	a4,40(sp)
80007ecc:	87ba                	mv	a5,a4
80007ece:	078a                	slli	a5,a5,0x2
80007ed0:	97ba                	add	a5,a5,a4
80007ed2:	00279713          	slli	a4,a5,0x2
80007ed6:	97ba                	add	a5,a5,a4
80007ed8:	078a                	slli	a5,a5,0x2
80007eda:	8c3e                	mv	s8,a5
80007edc:	4c81                	li	s9,0
80007ede:	5602                	lw	a2,32(sp)
80007ee0:	5692                	lw	a3,36(sp)
80007ee2:	8562                	mv	a0,s8
80007ee4:	85e6                	mv	a1,s9
80007ee6:	43c010ef          	jal	80009322 <__udivdi3>
80007eea:	872a                	mv	a4,a0
80007eec:	87ae                	mv	a5,a1
80007eee:	86be                	mv	a3,a5
80007ef0:	ee8d                	bnez	a3,80007f2a <.L25>
80007ef2:	86be                	mv	a3,a5
80007ef4:	e681                	bnez	a3,80007efc <.L17>
80007ef6:	478d                	li	a5,3
80007ef8:	02e7e963          	bltu	a5,a4,80007f2a <.L25>

80007efc <.L17>:
            *div_out = div;
80007efc:	47f2                	lw	a5,28(sp)
80007efe:	0807c733          	zext.h	a4,a5
80007f02:	4792                	lw	a5,4(sp)
80007f04:	00e79023          	sh	a4,0(a5) # 10000 <__AHB_SRAM_segment_size__+0x8000>
            *osc_out = (osc == HPM_UART_OSC_MAX) ? 0 : osc; /* osc == 0 in bitfield, oversample rate is 32 */
80007f08:	5732                	lw	a4,44(sp)
80007f0a:	02000793          	li	a5,32
80007f0e:	00f70663          	beq	a4,a5,80007f1a <.L19>
80007f12:	57b2                	lw	a5,44(sp)
80007f14:	0ff7f793          	zext.b	a5,a5
80007f18:	a011                	j	80007f1c <.L20>

80007f1a <.L19>:
80007f1a:	4781                	li	a5,0

80007f1c <.L20>:
80007f1c:	4702                	lw	a4,0(sp)
80007f1e:	00f70023          	sb	a5,0(a4)
            return true;
80007f22:	4785                	li	a5,1
80007f24:	a829                	j	80007f3e <.L8>

80007f26 <.L24>:
            continue;
80007f26:	0001                	nop
80007f28:	a011                	j	80007f2c <.L12>

80007f2a <.L25>:
            continue;
80007f2a:	0001                	nop

80007f2c <.L12>:
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80007f2c:	57b2                	lw	a5,44(sp)
80007f2e:	0789                	addi	a5,a5,2
80007f30:	d63e                	sw	a5,44(sp)

80007f32 <.L9>:
80007f32:	5732                	lw	a4,44(sp)
80007f34:	02000793          	li	a5,32
80007f38:	e6e7f2e3          	bgeu	a5,a4,80007d9c <.L21>
    return false;
80007f3c:	4781                	li	a5,0

80007f3e <.L8>:
}
80007f3e:	853e                	mv	a0,a5
80007f40:	40f6                	lw	ra,92(sp)
80007f42:	4466                	lw	s0,88(sp)
80007f44:	44d6                	lw	s1,84(sp)
80007f46:	4946                	lw	s2,80(sp)
80007f48:	49b6                	lw	s3,76(sp)
80007f4a:	4a26                	lw	s4,72(sp)
80007f4c:	4a96                	lw	s5,68(sp)
80007f4e:	4b06                	lw	s6,64(sp)
80007f50:	5bf2                	lw	s7,60(sp)
80007f52:	5c62                	lw	s8,56(sp)
80007f54:	5cd2                	lw	s9,52(sp)
80007f56:	6125                	addi	sp,sp,96
80007f58:	8082                	ret

Disassembly of section .text.uart_flush:

80007f5a <uart_flush>:
{
80007f5a:	1101                	addi	sp,sp,-32
80007f5c:	c62a                	sw	a0,12(sp)
    uint32_t retry = 0;
80007f5e:	ce02                	sw	zero,28(sp)
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80007f60:	a811                	j	80007f74 <.L60>

80007f62 <.L63>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80007f62:	4772                	lw	a4,28(sp)
80007f64:	6785                	lui	a5,0x1
80007f66:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80007f6a:	00e7eb63          	bltu	a5,a4,80007f80 <.L66>
        retry++;
80007f6e:	47f2                	lw	a5,28(sp)
80007f70:	0785                	addi	a5,a5,1
80007f72:	ce3e                	sw	a5,28(sp)

80007f74 <.L60>:
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80007f74:	47b2                	lw	a5,12(sp)
80007f76:	5bdc                	lw	a5,52(a5)
80007f78:	0407f793          	andi	a5,a5,64
80007f7c:	d3fd                	beqz	a5,80007f62 <.L63>
80007f7e:	a011                	j	80007f82 <.L62>

80007f80 <.L66>:
            break;
80007f80:	0001                	nop

80007f82 <.L62>:
    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80007f82:	4772                	lw	a4,28(sp)
80007f84:	6785                	lui	a5,0x1
80007f86:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80007f8a:	00e7f463          	bgeu	a5,a4,80007f92 <.L64>
        return status_timeout;
80007f8e:	478d                	li	a5,3
80007f90:	a011                	j	80007f94 <.L65>

80007f92 <.L64>:
    return status_success;
80007f92:	4781                	li	a5,0

80007f94 <.L65>:
}
80007f94:	853e                	mv	a0,a5
80007f96:	6105                	addi	sp,sp,32
80007f98:	8082                	ret

Disassembly of section .text.uart_init_rxline_idle_detection:

80007f9a <uart_init_rxline_idle_detection>:
{
80007f9a:	1101                	addi	sp,sp,-32
80007f9c:	ce06                	sw	ra,28(sp)
80007f9e:	c62a                	sw	a0,12(sp)
80007fa0:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_RX_IDLE_EN_MASK
80007fa2:	47b2                	lw	a5,12(sp)
80007fa4:	43dc                	lw	a5,4(a5)
80007fa6:	c007f713          	andi	a4,a5,-1024
80007faa:	47b2                	lw	a5,12(sp)
80007fac:	c3d8                	sw	a4,4(a5)
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80007fae:	47b2                	lw	a5,12(sp)
80007fb0:	43d8                	lw	a4,4(a5)
80007fb2:	00814783          	lbu	a5,8(sp)
80007fb6:	07a2                	slli	a5,a5,0x8
80007fb8:	1007f793          	andi	a5,a5,256
                    | UART_IDLE_CFG_RX_IDLE_THR_SET(rxidle_config.threshold)
80007fbc:	00b14683          	lbu	a3,11(sp)
80007fc0:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_RX_IDLE_COND_SET(rxidle_config.idle_cond);
80007fc2:	00a14783          	lbu	a5,10(sp)
80007fc6:	07a6                	slli	a5,a5,0x9
80007fc8:	2007f793          	andi	a5,a5,512
80007fcc:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80007fce:	8f5d                	or	a4,a4,a5
80007fd0:	47b2                	lw	a5,12(sp)
80007fd2:	c3d8                	sw	a4,4(a5)
    if (rxidle_config.detect_irq_enable) {
80007fd4:	00914783          	lbu	a5,9(sp)
80007fd8:	c791                	beqz	a5,80007fe4 <.L93>
        uart_enable_irq(ptr, uart_intr_rx_line_idle);
80007fda:	800005b7          	lui	a1,0x80000
80007fde:	4532                	lw	a0,12(sp)
80007fe0:	31ad                	jal	80007c4a <uart_enable_irq>
80007fe2:	a029                	j	80007fec <.L94>

80007fe4 <.L93>:
        uart_disable_irq(ptr, uart_intr_rx_line_idle);
80007fe4:	800005b7          	lui	a1,0x80000
80007fe8:	4532                	lw	a0,12(sp)
80007fea:	3191                	jal	80007c2e <uart_disable_irq>

80007fec <.L94>:
    return status_success;
80007fec:	4781                	li	a5,0
}
80007fee:	853e                	mv	a0,a5
80007ff0:	40f2                	lw	ra,28(sp)
80007ff2:	6105                	addi	sp,sp,32
80007ff4:	8082                	ret

Disassembly of section .text.write_pmp_cfg:

80007ff6 <write_pmp_cfg>:
{
80007ff6:	1141                	addi	sp,sp,-16
80007ff8:	c62a                	sw	a0,12(sp)
80007ffa:	c42e                	sw	a1,8(sp)
    switch (idx) {
80007ffc:	4722                	lw	a4,8(sp)
80007ffe:	478d                	li	a5,3
80008000:	04f70163          	beq	a4,a5,80008042 <.L11>
80008004:	4722                	lw	a4,8(sp)
80008006:	478d                	li	a5,3
80008008:	04e7e163          	bltu	a5,a4,8000804a <.L17>
8000800c:	4722                	lw	a4,8(sp)
8000800e:	4789                	li	a5,2
80008010:	02f70563          	beq	a4,a5,8000803a <.L13>
80008014:	4722                	lw	a4,8(sp)
80008016:	4789                	li	a5,2
80008018:	02e7e963          	bltu	a5,a4,8000804a <.L17>
8000801c:	47a2                	lw	a5,8(sp)
8000801e:	c791                	beqz	a5,8000802a <.L14>
80008020:	4722                	lw	a4,8(sp)
80008022:	4785                	li	a5,1
80008024:	00f70763          	beq	a4,a5,80008032 <.L15>
        break;
80008028:	a00d                	j	8000804a <.L17>

8000802a <.L14>:
        write_csr(CSR_PMPCFG0, value);
8000802a:	47b2                	lw	a5,12(sp)
8000802c:	3a079073          	csrw	pmpcfg0,a5
        break;
80008030:	a831                	j	8000804c <.L16>

80008032 <.L15>:
        write_csr(CSR_PMPCFG1, value);
80008032:	47b2                	lw	a5,12(sp)
80008034:	3a179073          	csrw	pmpcfg1,a5
        break;
80008038:	a811                	j	8000804c <.L16>

8000803a <.L13>:
        write_csr(CSR_PMPCFG2, value);
8000803a:	47b2                	lw	a5,12(sp)
8000803c:	3a279073          	csrw	pmpcfg2,a5
        break;
80008040:	a031                	j	8000804c <.L16>

80008042 <.L11>:
        write_csr(CSR_PMPCFG3, value);
80008042:	47b2                	lw	a5,12(sp)
80008044:	3a379073          	csrw	pmpcfg3,a5
        break;
80008048:	a011                	j	8000804c <.L16>

8000804a <.L17>:
        break;
8000804a:	0001                	nop

8000804c <.L16>:
}
8000804c:	0001                	nop
8000804e:	0141                	addi	sp,sp,16
80008050:	8082                	ret

Disassembly of section .text.write_pma_cfg:

80008052 <write_pma_cfg>:
{
80008052:	1141                	addi	sp,sp,-16
80008054:	c62a                	sw	a0,12(sp)
80008056:	c42e                	sw	a1,8(sp)
    switch (idx) {
80008058:	4722                	lw	a4,8(sp)
8000805a:	478d                	li	a5,3
8000805c:	04f70163          	beq	a4,a5,8000809e <.L82>
80008060:	4722                	lw	a4,8(sp)
80008062:	478d                	li	a5,3
80008064:	04e7e163          	bltu	a5,a4,800080a6 <.L88>
80008068:	4722                	lw	a4,8(sp)
8000806a:	4789                	li	a5,2
8000806c:	02f70563          	beq	a4,a5,80008096 <.L84>
80008070:	4722                	lw	a4,8(sp)
80008072:	4789                	li	a5,2
80008074:	02e7e963          	bltu	a5,a4,800080a6 <.L88>
80008078:	47a2                	lw	a5,8(sp)
8000807a:	c791                	beqz	a5,80008086 <.L85>
8000807c:	4722                	lw	a4,8(sp)
8000807e:	4785                	li	a5,1
80008080:	00f70763          	beq	a4,a5,8000808e <.L86>
        break;
80008084:	a00d                	j	800080a6 <.L88>

80008086 <.L85>:
        write_csr(CSR_PMACFG0, value);
80008086:	47b2                	lw	a5,12(sp)
80008088:	bc079073          	csrw	0xbc0,a5
        break;
8000808c:	a831                	j	800080a8 <.L87>

8000808e <.L86>:
        write_csr(CSR_PMACFG1, value);
8000808e:	47b2                	lw	a5,12(sp)
80008090:	bc179073          	csrw	0xbc1,a5
        break;
80008094:	a811                	j	800080a8 <.L87>

80008096 <.L84>:
        write_csr(CSR_PMACFG2, value);
80008096:	47b2                	lw	a5,12(sp)
80008098:	bc279073          	csrw	0xbc2,a5
        break;
8000809c:	a031                	j	800080a8 <.L87>

8000809e <.L82>:
        write_csr(CSR_PMACFG3, value);
8000809e:	47b2                	lw	a5,12(sp)
800080a0:	bc379073          	csrw	0xbc3,a5
        break;
800080a4:	a011                	j	800080a8 <.L87>

800080a6 <.L88>:
        break;
800080a6:	0001                	nop

800080a8 <.L87>:
}
800080a8:	0001                	nop
800080aa:	0141                	addi	sp,sp,16
800080ac:	8082                	ret

Disassembly of section .text.pmp_config:

800080ae <pmp_config>:

    return status;
}

hpm_stat_t pmp_config(const pmp_entry_t *entry, uint32_t num_of_entries)
{
800080ae:	7139                	addi	sp,sp,-64
800080b0:	de06                	sw	ra,60(sp)
800080b2:	c62a                	sw	a0,12(sp)
800080b4:	c42e                	sw	a1,8(sp)
    hpm_stat_t status = status_invalid_argument;
800080b6:	4789                	li	a5,2
800080b8:	d63e                	sw	a5,44(sp)
    do {
        HPM_BREAK_IF((entry == NULL) || (num_of_entries < 1U) || (num_of_entries > PMP_ENTRY_MAX));
800080ba:	47b2                	lw	a5,12(sp)
800080bc:	0e078463          	beqz	a5,800081a4 <.L142>
800080c0:	47a2                	lw	a5,8(sp)
800080c2:	c3ed                	beqz	a5,800081a4 <.L142>
800080c4:	4722                	lw	a4,8(sp)
800080c6:	47c1                	li	a5,16
800080c8:	0ce7ee63          	bltu	a5,a4,800081a4 <.L142>

        status = status_success;
800080cc:	d602                	sw	zero,44(sp)

800080ce <.LBB47>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
800080ce:	d402                	sw	zero,40(sp)
800080d0:	a0d1                	j	80008194 <.L143>

800080d2 <.L146>:
            uint32_t idx = i / 4;
800080d2:	57a2                	lw	a5,40(sp)
800080d4:	8389                	srli	a5,a5,0x2
800080d6:	d23e                	sw	a5,36(sp)
            uint32_t offset = (i * 8) & 0x1F;
800080d8:	57a2                	lw	a5,40(sp)
800080da:	078e                	slli	a5,a5,0x3
800080dc:	8be1                	andi	a5,a5,24
800080de:	d03e                	sw	a5,32(sp)
            uint32_t pmp_cfg = read_pmp_cfg(idx);
800080e0:	5512                	lw	a0,36(sp)
800080e2:	a89fc0ef          	jal	80004b6a <read_pmp_cfg>
800080e6:	ce2a                	sw	a0,28(sp)

            /* Check if the PMP entry is locked */
            uint32_t pmpi_cfg = (pmp_cfg & (0xFFUL << offset)) >> offset;
800080e8:	5782                	lw	a5,32(sp)
800080ea:	0ff00713          	li	a4,255
800080ee:	00f71733          	sll	a4,a4,a5
800080f2:	47f2                	lw	a5,28(sp)
800080f4:	8f7d                	and	a4,a4,a5
800080f6:	5782                	lw	a5,32(sp)
800080f8:	00f757b3          	srl	a5,a4,a5
800080fc:	cc3e                	sw	a5,24(sp)
            if ((pmpi_cfg & PMP_REG_LOCK_MASK) != 0) {
800080fe:	47e2                	lw	a5,24(sp)
80008100:	0807f793          	andi	a5,a5,128
80008104:	c781                	beqz	a5,8000810c <.L144>
                status = status_fail;
80008106:	4785                	li	a5,1
80008108:	d63e                	sw	a5,44(sp)
                break;
8000810a:	a849                	j	8000819c <.L145>

8000810c <.L144>:
            }

            pmp_cfg &= ~(0xFFUL << offset);
8000810c:	5782                	lw	a5,32(sp)
8000810e:	0ff00713          	li	a4,255
80008112:	00f717b3          	sll	a5,a4,a5
80008116:	fff7c793          	not	a5,a5
8000811a:	4772                	lw	a4,28(sp)
8000811c:	8ff9                	and	a5,a5,a4
8000811e:	ce3e                	sw	a5,28(sp)
            pmp_cfg |= ((uint32_t)entry->pmp_cfg.val) << offset;
80008120:	47b2                	lw	a5,12(sp)
80008122:	0007c783          	lbu	a5,0(a5)
80008126:	873e                	mv	a4,a5
80008128:	5782                	lw	a5,32(sp)
8000812a:	00f717b3          	sll	a5,a4,a5
8000812e:	4772                	lw	a4,28(sp)
80008130:	8fd9                	or	a5,a5,a4
80008132:	ce3e                	sw	a5,28(sp)
            write_pmp_addr(entry->pmp_addr, i);
80008134:	47b2                	lw	a5,12(sp)
80008136:	43dc                	lw	a5,4(a5)
80008138:	55a2                	lw	a1,40(sp)
8000813a:	853e                	mv	a0,a5
8000813c:	a9dfc0ef          	jal	80004bd8 <write_pmp_addr>
            write_pmp_cfg(pmp_cfg, idx);
80008140:	5592                	lw	a1,36(sp)
80008142:	4572                	lw	a0,28(sp)
80008144:	3d4d                	jal	80007ff6 <write_pmp_cfg>
#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
            uint32_t pma_cfg = read_pma_cfg(idx);
80008146:	5512                	lw	a0,36(sp)
80008148:	b37fc0ef          	jal	80004c7e <read_pma_cfg>
8000814c:	ca2a                	sw	a0,20(sp)
            pma_cfg &= ~(0xFFUL << offset);
8000814e:	5782                	lw	a5,32(sp)
80008150:	0ff00713          	li	a4,255
80008154:	00f717b3          	sll	a5,a4,a5
80008158:	fff7c793          	not	a5,a5
8000815c:	4752                	lw	a4,20(sp)
8000815e:	8ff9                	and	a5,a5,a4
80008160:	ca3e                	sw	a5,20(sp)
            pma_cfg |= ((uint32_t)entry->pma_cfg.val) << offset;
80008162:	47b2                	lw	a5,12(sp)
80008164:	0087c783          	lbu	a5,8(a5)
80008168:	873e                	mv	a4,a5
8000816a:	5782                	lw	a5,32(sp)
8000816c:	00f717b3          	sll	a5,a4,a5
80008170:	4752                	lw	a4,20(sp)
80008172:	8fd9                	or	a5,a5,a4
80008174:	ca3e                	sw	a5,20(sp)
            write_pma_cfg(pma_cfg, idx);
80008176:	5592                	lw	a1,36(sp)
80008178:	4552                	lw	a0,20(sp)
8000817a:	3de1                	jal	80008052 <write_pma_cfg>
            write_pma_addr(entry->pma_addr, i);
8000817c:	47b2                	lw	a5,12(sp)
8000817e:	47dc                	lw	a5,12(a5)
80008180:	55a2                	lw	a1,40(sp)
80008182:	853e                	mv	a0,a5
80008184:	b69fc0ef          	jal	80004cec <write_pma_addr>
#endif
            ++entry;
80008188:	47b2                	lw	a5,12(sp)
8000818a:	07c1                	addi	a5,a5,16
8000818c:	c63e                	sw	a5,12(sp)

8000818e <.LBE48>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
8000818e:	57a2                	lw	a5,40(sp)
80008190:	0785                	addi	a5,a5,1
80008192:	d43e                	sw	a5,40(sp)

80008194 <.L143>:
80008194:	5722                	lw	a4,40(sp)
80008196:	47a2                	lw	a5,8(sp)
80008198:	f2f76de3          	bltu	a4,a5,800080d2 <.L146>

8000819c <.L145>:
        }

        /* Only call fencei if all entries were configured successfully */
        if (status == status_success) {
8000819c:	57b2                	lw	a5,44(sp)
8000819e:	e399                	bnez	a5,800081a4 <.L142>
            fencei();
800081a0:	0000100f          	fence.i

800081a4 <.L142>:
        }

    } while (false);

    return status;
800081a4:	57b2                	lw	a5,44(sp)
}
800081a6:	853e                	mv	a0,a5
800081a8:	50f2                	lw	ra,60(sp)
800081aa:	6121                	addi	sp,sp,64
800081ac:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

800081ae <pwmv2_shadow_register_lock>:
{
800081ae:	1141                	addi	sp,sp,-16
800081b0:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
800081b2:	47b2                	lw	a5,12(sp)
800081b4:	5ff8                	lw	a4,124(a5)
800081b6:	800007b7          	lui	a5,0x80000
800081ba:	8f5d                	or	a4,a4,a5
800081bc:	47b2                	lw	a5,12(sp)
800081be:	dff8                	sw	a4,124(a5)
}
800081c0:	0001                	nop
800081c2:	0141                	addi	sp,sp,16
800081c4:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

800081c6 <pwmv2_set_shadow_val>:
{
800081c6:	1141                	addi	sp,sp,-16
800081c8:	c62a                	sw	a0,12(sp)
800081ca:	87ae                	mv	a5,a1
800081cc:	c232                	sw	a2,4(sp)
800081ce:	00f105a3          	sb	a5,11(sp)
800081d2:	87b6                	mv	a5,a3
800081d4:	00f10523          	sb	a5,10(sp)
800081d8:	87ba                	mv	a5,a4
800081da:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
800081de:	4792                	lw	a5,4(sp)
800081e0:	00879713          	slli	a4,a5,0x8
800081e4:	00914783          	lbu	a5,9(sp)
800081e8:	079e                	slli	a5,a5,0x7
800081ea:	00f766b3          	or	a3,a4,a5
800081ee:	00a14703          	lbu	a4,10(sp)
800081f2:	00b14783          	lbu	a5,11(sp)
800081f6:	8f55                	or	a4,a4,a3
800081f8:	46b2                	lw	a3,12(sp)
800081fa:	078a                	slli	a5,a5,0x2
800081fc:	97b6                	add	a5,a5,a3
800081fe:	c798                	sw	a4,8(a5)
}
80008200:	0001                	nop
80008202:	0141                	addi	sp,sp,16
80008204:	8082                	ret

Disassembly of section .text.pwmv2_set_dead_area_hrpwm:

80008206 <pwmv2_set_dead_area_hrpwm>:
{
80008206:	1141                	addi	sp,sp,-16
80008208:	c62a                	sw	a0,12(sp)
8000820a:	87ae                	mv	a5,a1
8000820c:	8736                	mv	a4,a3
8000820e:	00f105a3          	sb	a5,11(sp)
80008212:	87b2                	mv	a5,a2
80008214:	00f11423          	sh	a5,8(sp)
80008218:	87ba                	mv	a5,a4
8000821a:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[chn].DEAD_AREA = PWMV2_PWM_DEAD_AREA_DEAD_AREA_SET(((uint32_t)dead_cycle << 8) | dead_hrpwm);
8000821e:	00815783          	lhu	a5,8(sp)
80008222:	00879713          	slli	a4,a5,0x8
80008226:	00a14783          	lbu	a5,10(sp)
8000822a:	00f766b3          	or	a3,a4,a5
8000822e:	00b14783          	lbu	a5,11(sp)
80008232:	01000737          	lui	a4,0x1000
80008236:	177d                	addi	a4,a4,-1 # ffffff <__FLASH_segment_size__+0x2fff>
80008238:	8f75                	and	a4,a4,a3
8000823a:	46b2                	lw	a3,12(sp)
8000823c:	07c1                	addi	a5,a5,16 # 80000010 <_extram_size+0x7e000010>
8000823e:	0792                	slli	a5,a5,0x4
80008240:	97b6                	add	a5,a5,a3
80008242:	c798                	sw	a4,8(a5)
}
80008244:	0001                	nop
80008246:	0141                	addi	sp,sp,16
80008248:	8082                	ret

Disassembly of section .text.pwmv2_deinit:

8000824a <pwmv2_deinit>:
{
8000824a:	1101                	addi	sp,sp,-32
8000824c:	c62a                	sw	a0,12(sp)
    pwm_x->IRQ_EN_CMP = 0;
8000824e:	47b2                	lw	a5,12(sp)
80008250:	4207a823          	sw	zero,1072(a5)
    pwm_x->IRQ_EN_RELOAD = 0;
80008254:	47b2                	lw	a5,12(sp)
80008256:	4207aa23          	sw	zero,1076(a5)
    pwm_x->IRQ_EN_CAP_POS = 0;
8000825a:	47b2                	lw	a5,12(sp)
8000825c:	4207ac23          	sw	zero,1080(a5)
    pwm_x->IRQ_EN_CAP_NEG = 0;
80008260:	47b2                	lw	a5,12(sp)
80008262:	4207ae23          	sw	zero,1084(a5)
    pwm_x->IRQ_EN_FAULT = 0;
80008266:	47b2                	lw	a5,12(sp)
80008268:	4407a023          	sw	zero,1088(a5)
    pwm_x->IRQ_EN_BURSTEND = 0;
8000826c:	47b2                	lw	a5,12(sp)
8000826e:	4407a223          	sw	zero,1092(a5)
    pwm_x->IRQ_EN = 0;
80008272:	47b2                	lw	a5,12(sp)
80008274:	4007a223          	sw	zero,1028(a5)
    pwm_x->DMA_EN = 0;
80008278:	47b2                	lw	a5,12(sp)
8000827a:	4807a023          	sw	zero,1152(a5)
    pwm_x->IRQ_STS = pwm_x->IRQ_STS;
8000827e:	47b2                	lw	a5,12(sp)
80008280:	4007a703          	lw	a4,1024(a5)
80008284:	47b2                	lw	a5,12(sp)
80008286:	40e7a023          	sw	a4,1024(a5)
    pwm_x->IRQ_STS_CMP = pwm_x->IRQ_STS_CMP;
8000828a:	47b2                	lw	a5,12(sp)
8000828c:	4107a703          	lw	a4,1040(a5)
80008290:	47b2                	lw	a5,12(sp)
80008292:	40e7a823          	sw	a4,1040(a5)
    pwm_x->IRQ_STS_RELOAD = pwm_x->IRQ_STS_RELOAD;
80008296:	47b2                	lw	a5,12(sp)
80008298:	4147a703          	lw	a4,1044(a5)
8000829c:	47b2                	lw	a5,12(sp)
8000829e:	40e7aa23          	sw	a4,1044(a5)
    pwm_x->IRQ_STS_CAP_POS = pwm_x->IRQ_STS_CAP_POS;
800082a2:	47b2                	lw	a5,12(sp)
800082a4:	4187a703          	lw	a4,1048(a5)
800082a8:	47b2                	lw	a5,12(sp)
800082aa:	40e7ac23          	sw	a4,1048(a5)
    pwm_x->IRQ_STS_CAP_NEG = pwm_x->IRQ_STS_CAP_NEG;
800082ae:	47b2                	lw	a5,12(sp)
800082b0:	41c7a703          	lw	a4,1052(a5)
800082b4:	47b2                	lw	a5,12(sp)
800082b6:	40e7ae23          	sw	a4,1052(a5)
    pwm_x->IRQ_STS_FAULT = pwm_x->IRQ_STS_FAULT;
800082ba:	47b2                	lw	a5,12(sp)
800082bc:	4207a703          	lw	a4,1056(a5)
800082c0:	47b2                	lw	a5,12(sp)
800082c2:	42e7a023          	sw	a4,1056(a5)
    pwm_x->IRQ_STS_BURSTEND = pwm_x->IRQ_STS_BURSTEND;
800082c6:	47b2                	lw	a5,12(sp)
800082c8:	4247a703          	lw	a4,1060(a5)
800082cc:	47b2                	lw	a5,12(sp)
800082ce:	42e7a223          	sw	a4,1060(a5)
    pwm_x->GLB_CTRL = 0;
800082d2:	47b2                	lw	a5,12(sp)
800082d4:	1e07a823          	sw	zero,496(a5)
    pwm_x->GLB_CTRL2 = 0;
800082d8:	47b2                	lw	a5,12(sp)
800082da:	1e07aa23          	sw	zero,500(a5)
    pwm_x->CNT_GLBCFG = 0;
800082de:	47b2                	lw	a5,12(sp)
800082e0:	5407a023          	sw	zero,1344(a5)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_MASK;
800082e4:	47b2                	lw	a5,12(sp)
800082e6:	5407a703          	lw	a4,1344(a5)
800082ea:	6785                	lui	a5,0x1
800082ec:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
800082f0:	8f5d                	or	a4,a4,a5
800082f2:	47b2                	lw	a5,12(sp)
800082f4:	54e7a023          	sw	a4,1344(a5)

800082f8 <.LBB2>:
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
800082f8:	00010fa3          	sb	zero,31(sp)
800082fc:	a839                	j	8000831a <.L12>

800082fe <.L13>:
        pwm_x->CMP[i].CFG = 0;
800082fe:	01f14783          	lbu	a5,31(sp)
80008302:	4732                	lw	a4,12(sp)
80008304:	08078793          	addi	a5,a5,128
80008308:	0792                	slli	a5,a5,0x4
8000830a:	97ba                	add	a5,a5,a4
8000830c:	0007a023          	sw	zero,0(a5)
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
80008310:	01f14783          	lbu	a5,31(sp)
80008314:	0785                	addi	a5,a5,1
80008316:	00f10fa3          	sb	a5,31(sp)

8000831a <.L12>:
8000831a:	01f14703          	lbu	a4,31(sp)
8000831e:	47dd                	li	a5,23
80008320:	fce7ffe3          	bgeu	a5,a4,800082fe <.L13>

80008324 <.LBB3>:
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
80008324:	00010f23          	sb	zero,30(sp)
80008328:	a83d                	j	80008366 <.L14>

8000832a <.L15>:
        pwm_x->PWM[i].CFG0 = 0;
8000832a:	01e14783          	lbu	a5,30(sp)
8000832e:	4732                	lw	a4,12(sp)
80008330:	07c1                	addi	a5,a5,16
80008332:	0792                	slli	a5,a5,0x4
80008334:	97ba                	add	a5,a5,a4
80008336:	0007a023          	sw	zero,0(a5)
        pwm_x->PWM[i].CFG1 = PWMV2_PWM_CFG1_FORCE_TIME_SET(pwm_force_none);
8000833a:	01e14783          	lbu	a5,30(sp)
8000833e:	4732                	lw	a4,12(sp)
80008340:	07c1                	addi	a5,a5,16
80008342:	0792                	slli	a5,a5,0x4
80008344:	97ba                	add	a5,a5,a4
80008346:	00030737          	lui	a4,0x30
8000834a:	c3d8                	sw	a4,4(a5)
        pwm_x->PWM[i].DEAD_AREA = 0;
8000834c:	01e14783          	lbu	a5,30(sp)
80008350:	4732                	lw	a4,12(sp)
80008352:	07c1                	addi	a5,a5,16
80008354:	0792                	slli	a5,a5,0x4
80008356:	97ba                	add	a5,a5,a4
80008358:	0007a423          	sw	zero,8(a5)
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
8000835c:	01e14783          	lbu	a5,30(sp)
80008360:	0785                	addi	a5,a5,1
80008362:	00f10f23          	sb	a5,30(sp)

80008366 <.L14>:
80008366:	01e14703          	lbu	a4,30(sp)
8000836a:	479d                	li	a5,7
8000836c:	fae7ffe3          	bgeu	a5,a4,8000832a <.L15>

80008370 <.LBB4>:
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
80008370:	00010ea3          	sb	zero,29(sp)
80008374:	a805                	j	800083a4 <.L16>

80008376 <.L17>:
        pwm_x->CAL[i].CFG0 = 0;
80008376:	01d14783          	lbu	a5,29(sp)
8000837a:	4732                	lw	a4,12(sp)
8000837c:	06078793          	addi	a5,a5,96
80008380:	0792                	slli	a5,a5,0x4
80008382:	97ba                	add	a5,a5,a4
80008384:	0007a023          	sw	zero,0(a5)
        pwm_x->CAL[i].CFG1 = 0;
80008388:	01d14783          	lbu	a5,29(sp)
8000838c:	4732                	lw	a4,12(sp)
8000838e:	06078793          	addi	a5,a5,96
80008392:	0792                	slli	a5,a5,0x4
80008394:	97ba                	add	a5,a5,a4
80008396:	0007a223          	sw	zero,4(a5)
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
8000839a:	01d14783          	lbu	a5,29(sp)
8000839e:	0785                	addi	a5,a5,1
800083a0:	00f10ea3          	sb	a5,29(sp)

800083a4 <.L16>:
800083a4:	01d14703          	lbu	a4,29(sp)
800083a8:	47bd                	li	a5,15
800083aa:	fce7f6e3          	bgeu	a5,a4,80008376 <.L17>

800083ae <.LBE4>:
}
800083ae:	0001                	nop
800083b0:	0001                	nop
800083b2:	6105                	addi	sp,sp,32
800083b4:	8082                	ret

Disassembly of section .text.pwmv2_config_cmp:

800083b6 <pwmv2_config_cmp>:
{
800083b6:	1101                	addi	sp,sp,-32
800083b8:	ce06                	sw	ra,28(sp)
800083ba:	c62a                	sw	a0,12(sp)
800083bc:	87ae                	mv	a5,a1
800083be:	c232                	sw	a2,4(sp)
800083c0:	00f105a3          	sb	a5,11(sp)
    pwmv2_select_cmp_source(pwm_x, index, config->cmp_source, config->cmp_source_index);
800083c4:	4792                	lw	a5,4(sp)
800083c6:	0067c703          	lbu	a4,6(a5)
800083ca:	4792                	lw	a5,4(sp)
800083cc:	0087c683          	lbu	a3,8(a5)
800083d0:	00b14783          	lbu	a5,11(sp)
800083d4:	863a                	mv	a2,a4
800083d6:	85be                	mv	a1,a5
800083d8:	4532                	lw	a0,12(sp)
800083da:	a73fc0ef          	jal	80004e4c <pwmv2_select_cmp_source>
    pwmv2_cmp_update_trig_time(pwm_x, index, config->update_trigger);
800083de:	4792                	lw	a5,4(sp)
800083e0:	00a7c703          	lbu	a4,10(a5)
800083e4:	00b14783          	lbu	a5,11(sp)
800083e8:	863a                	mv	a2,a4
800083ea:	85be                	mv	a1,a5
800083ec:	4532                	lw	a0,12(sp)
800083ee:	a0dfc0ef          	jal	80004dfa <pwmv2_cmp_update_trig_time>
    if (config->update_trigger == pwm_shadow_register_update_on_trigmux) {
800083f2:	4792                	lw	a5,4(sp)
800083f4:	00a7c703          	lbu	a4,10(a5)
800083f8:	478d                	li	a5,3
800083fa:	00f71c63          	bne	a4,a5,80008412 <.L19>
        pwmv2_select_cmp_trigmux(pwm_x, index, config->update_trigger_index);
800083fe:	4792                	lw	a5,4(sp)
80008400:	00b7c703          	lbu	a4,11(a5)
80008404:	00b14783          	lbu	a5,11(sp)
80008408:	863a                	mv	a2,a4
8000840a:	85be                	mv	a1,a5
8000840c:	4532                	lw	a0,12(sp)
8000840e:	99bfc0ef          	jal	80004da8 <pwmv2_select_cmp_trigmux>

80008412 <.L19>:
    if (index >= PWM_CMP_UNABLE_OUTPUT_INDEX) {
80008412:	00b14703          	lbu	a4,11(sp)
80008416:	47bd                	li	a5,15
80008418:	00e7fc63          	bgeu	a5,a4,80008430 <.L20>
        pwmv2_cmp_select_counter(pwm_x, index, config->cmp_source_index);
8000841c:	4792                	lw	a5,4(sp)
8000841e:	0087c703          	lbu	a4,8(a5)
80008422:	00b14783          	lbu	a5,11(sp)
80008426:	863a                	mv	a2,a4
80008428:	85be                	mv	a1,a5
8000842a:	4532                	lw	a0,12(sp)
8000842c:	a7ffc0ef          	jal	80004eaa <pwmv2_cmp_select_counter>

80008430 <.L20>:
    if (config->cmp_source == cmp_value_from_shadow_val) {
80008430:	4792                	lw	a5,4(sp)
80008432:	0067c783          	lbu	a5,6(a5)
80008436:	e7a9                	bnez	a5,80008480 <.L24>
        pwmv2_shadow_register_unlock(pwm_x);
80008438:	4532                	lw	a0,12(sp)
8000843a:	959fc0ef          	jal	80004d92 <pwmv2_shadow_register_unlock>
        if (config->enable_hrcmp) {
8000843e:	4792                	lw	a5,4(sp)
80008440:	0057c783          	lbu	a5,5(a5)
80008444:	c385                	beqz	a5,80008464 <.L22>
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, config->hrcmp, config->enable_half_cmp);
80008446:	4792                	lw	a5,4(sp)
80008448:	0087c583          	lbu	a1,8(a5)
8000844c:	4792                	lw	a5,4(sp)
8000844e:	4390                	lw	a2,0(a5)
80008450:	4792                	lw	a5,4(sp)
80008452:	00c7c683          	lbu	a3,12(a5)
80008456:	4792                	lw	a5,4(sp)
80008458:	0047c783          	lbu	a5,4(a5)
8000845c:	873e                	mv	a4,a5
8000845e:	4532                	lw	a0,12(sp)
80008460:	339d                	jal	800081c6 <pwmv2_set_shadow_val>
80008462:	a829                	j	8000847c <.L23>

80008464 <.L22>:
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, 0, config->enable_half_cmp);
80008464:	4792                	lw	a5,4(sp)
80008466:	0087c583          	lbu	a1,8(a5)
8000846a:	4792                	lw	a5,4(sp)
8000846c:	4390                	lw	a2,0(a5)
8000846e:	4792                	lw	a5,4(sp)
80008470:	0047c783          	lbu	a5,4(a5)
80008474:	873e                	mv	a4,a5
80008476:	4681                	li	a3,0
80008478:	4532                	lw	a0,12(sp)
8000847a:	33b1                	jal	800081c6 <pwmv2_set_shadow_val>

8000847c <.L23>:
        pwmv2_shadow_register_lock(pwm_x);
8000847c:	4532                	lw	a0,12(sp)
8000847e:	3b05                	jal	800081ae <pwmv2_shadow_register_lock>

80008480 <.L24>:
}
80008480:	0001                	nop
80008482:	40f2                	lw	ra,28(sp)
80008484:	6105                	addi	sp,sp,32
80008486:	8082                	ret

Disassembly of section .text.pwmv2_setup_waveform_in_pair:

80008488 <pwmv2_setup_waveform_in_pair>:
}

hpm_stat_t pwmv2_setup_waveform_in_pair(PWMV2_Type *pwm_x, pwm_channel_t chn,
                        pwmv2_pair_config_t *pwm_pair_config, uint8_t cmp_start_index,
                        pwmv2_cmp_config_t *cmp, uint8_t cmp_num)
{
80008488:	7179                	addi	sp,sp,-48
8000848a:	d606                	sw	ra,44(sp)
8000848c:	c62a                	sw	a0,12(sp)
8000848e:	c232                	sw	a2,4(sp)
80008490:	c03a                	sw	a4,0(sp)
80008492:	873e                	mv	a4,a5
80008494:	87ae                	mv	a5,a1
80008496:	00f105a3          	sb	a5,11(sp)
8000849a:	87b6                	mv	a5,a3
8000849c:	00f10523          	sb	a5,10(sp)
800084a0:	87ba                	mv	a5,a4
800084a2:	00f104a3          	sb	a5,9(sp)
    uint8_t i;

    for (i =  0; i < cmp_num; i++) {
800084a6:	00010fa3          	sb	zero,31(sp)
800084aa:	a03d                	j	800084d8 <.L34>

800084ac <.L35>:
        pwmv2_config_cmp(pwm_x, cmp_start_index + i, &cmp[i]);
800084ac:	00a14783          	lbu	a5,10(sp)
800084b0:	873e                	mv	a4,a5
800084b2:	01f14783          	lbu	a5,31(sp)
800084b6:	97ba                	add	a5,a5,a4
800084b8:	0ff7f693          	zext.b	a3,a5
800084bc:	01f14783          	lbu	a5,31(sp)
800084c0:	0792                	slli	a5,a5,0x4
800084c2:	4702                	lw	a4,0(sp)
800084c4:	97ba                	add	a5,a5,a4
800084c6:	863e                	mv	a2,a5
800084c8:	85b6                	mv	a1,a3
800084ca:	4532                	lw	a0,12(sp)
800084cc:	35ed                	jal	800083b6 <pwmv2_config_cmp>
    for (i =  0; i < cmp_num; i++) {
800084ce:	01f14783          	lbu	a5,31(sp)
800084d2:	0785                	addi	a5,a5,1
800084d4:	00f10fa3          	sb	a5,31(sp)

800084d8 <.L34>:
800084d8:	01f14703          	lbu	a4,31(sp)
800084dc:	00914783          	lbu	a5,9(sp)
800084e0:	fcf766e3          	bltu	a4,a5,800084ac <.L35>
    }
    pwmv2_config_pwm(pwm_x, chn, &pwm_pair_config->pwm[0], true);
800084e4:	4712                	lw	a4,4(sp)
800084e6:	00b14783          	lbu	a5,11(sp)
800084ea:	4685                	li	a3,1
800084ec:	863a                	mv	a2,a4
800084ee:	85be                	mv	a1,a5
800084f0:	4532                	lw	a0,12(sp)
800084f2:	a69fc0ef          	jal	80004f5a <pwmv2_config_pwm>
    pwmv2_config_pwm(pwm_x, chn + 1, &pwm_pair_config->pwm[1], true);
800084f6:	00b14783          	lbu	a5,11(sp)
800084fa:	0785                	addi	a5,a5,1
800084fc:	0ff7f713          	zext.b	a4,a5
80008500:	4792                	lw	a5,4(sp)
80008502:	07f1                	addi	a5,a5,28
80008504:	4685                	li	a3,1
80008506:	863e                	mv	a2,a5
80008508:	85ba                	mv	a1,a4
8000850a:	4532                	lw	a0,12(sp)
8000850c:	a4ffc0ef          	jal	80004f5a <pwmv2_config_pwm>

    return status_success;
80008510:	4781                	li	a5,0
}
80008512:	853e                	mv	a0,a5
80008514:	50b2                	lw	ra,44(sp)
80008516:	6145                	addi	sp,sp,48
80008518:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_freq_in_hz:

8000851a <pllctlv2_get_pll_freq_in_hz>:
        }
    }
}

uint32_t pllctlv2_get_pll_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll)
{
8000851a:	7139                	addi	sp,sp,-64
8000851c:	de06                	sw	ra,60(sp)
8000851e:	c62a                	sw	a0,12(sp)
80008520:	87ae                	mv	a5,a1
80008522:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80008526:	d602                	sw	zero,44(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008528:	47b2                	lw	a5,12(sp)
8000852a:	12078963          	beqz	a5,8000865c <.L34>
8000852e:	00b14703          	lbu	a4,11(sp)
80008532:	4789                	li	a5,2
80008534:	12e7e463          	bltu	a5,a4,8000865c <.L34>

80008538 <.LBB3>:
        uint32_t mfi = PLLCTLV2_PLL_MFI_MFI_GET(ptr->PLL[pll].MFI);
80008538:	00b14783          	lbu	a5,11(sp)
8000853c:	4732                	lw	a4,12(sp)
8000853e:	0785                	addi	a5,a5,1
80008540:	079e                	slli	a5,a5,0x7
80008542:	97ba                	add	a5,a5,a4
80008544:	439c                	lw	a5,0(a5)
80008546:	07f7f793          	andi	a5,a5,127
8000854a:	d23e                	sw	a5,36(sp)
        uint32_t mfn = PLLCTLV2_PLL_MFN_MFN_GET(ptr->PLL[pll].MFN);
8000854c:	00b14783          	lbu	a5,11(sp)
80008550:	4732                	lw	a4,12(sp)
80008552:	0785                	addi	a5,a5,1
80008554:	079e                	slli	a5,a5,0x7
80008556:	97ba                	add	a5,a5,a4
80008558:	43d8                	lw	a4,4(a5)
8000855a:	400007b7          	lui	a5,0x40000
8000855e:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008560:	8ff9                	and	a5,a5,a4
80008562:	d03e                	sw	a5,32(sp)
        uint32_t mfd = PLLCTLV2_PLL_MFD_MFD_GET(ptr->PLL[pll].MFD);
80008564:	00b14783          	lbu	a5,11(sp)
80008568:	4732                	lw	a4,12(sp)
8000856a:	0785                	addi	a5,a5,1
8000856c:	079e                	slli	a5,a5,0x7
8000856e:	97ba                	add	a5,a5,a4
80008570:	4798                	lw	a4,8(a5)
80008572:	400007b7          	lui	a5,0x40000
80008576:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008578:	8ff9                	and	a5,a5,a4
8000857a:	ce3e                	sw	a5,28(sp)
        /* Trade-off for avoiding the float computing.
         * Ensure both `mfd` and `PLLCTLV2_PLL_XTAL_FREQ` are n * `FREQ_1MHz`, n is a positive integer
         */
        assert((mfd / FREQ_1MHz) * FREQ_1MHz == mfd);
8000857c:	4772                	lw	a4,28(sp)
8000857e:	431be7b7          	lui	a5,0x431be
80008582:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008586:	02f737b3          	mulhu	a5,a4,a5
8000858a:	83c9                	srli	a5,a5,0x12
8000858c:	000f46b7          	lui	a3,0xf4
80008590:	24068693          	addi	a3,a3,576 # f4240 <__AXI_SRAM_segment_size__+0x74240>
80008594:	02d787b3          	mul	a5,a5,a3
80008598:	40f707b3          	sub	a5,a4,a5
8000859c:	cb89                	beqz	a5,800085ae <.L35>
8000859e:	06f00613          	li	a2,111
800085a2:	10018593          	addi	a1,gp,256 # 80003998 <.LC0>
800085a6:	14018513          	addi	a0,gp,320 # 800039d8 <.LC1>
800085aa:	f0ffc0ef          	jal	800054b8 <__SEGGER_RTL_X_assert>

800085ae <.L35>:
        assert((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * FREQ_1MHz == PLLCTLV2_PLL_XTAL_FREQ);

        uint32_t scaled_num;
        uint32_t scaled_denom;
        uint32_t shifted_mfn;
        uint32_t max_mfn = 0xFFFFFFFF / (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz);
800085ae:	0aaab7b7          	lui	a5,0xaaab
800085b2:	aaa78793          	addi	a5,a5,-1366 # aaaaaaa <_extram_size+0x8aaaaaa>
800085b6:	cc3e                	sw	a5,24(sp)
        if (mfn < max_mfn) {
800085b8:	5702                	lw	a4,32(sp)
800085ba:	47e2                	lw	a5,24(sp)
800085bc:	02f77f63          	bgeu	a4,a5,800085fa <.L36>
            scaled_num =  (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * mfn;
800085c0:	5702                	lw	a4,32(sp)
800085c2:	87ba                	mv	a5,a4
800085c4:	0786                	slli	a5,a5,0x1
800085c6:	97ba                	add	a5,a5,a4
800085c8:	078e                	slli	a5,a5,0x3
800085ca:	c83e                	sw	a5,16(sp)
            scaled_denom = mfd / FREQ_1MHz;
800085cc:	4772                	lw	a4,28(sp)
800085ce:	431be7b7          	lui	a5,0x431be
800085d2:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
800085d6:	02f737b3          	mulhu	a5,a4,a5
800085da:	83c9                	srli	a5,a5,0x12
800085dc:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + scaled_num / scaled_denom;
800085de:	5712                	lw	a4,36(sp)
800085e0:	016e37b7          	lui	a5,0x16e3
800085e4:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
800085e8:	02f70733          	mul	a4,a4,a5
800085ec:	46c2                	lw	a3,16(sp)
800085ee:	47d2                	lw	a5,20(sp)
800085f0:	02f6d7b3          	divu	a5,a3,a5
800085f4:	97ba                	add	a5,a5,a4
800085f6:	d63e                	sw	a5,44(sp)
800085f8:	a095                	j	8000865c <.L34>

800085fa <.L36>:
        } else {
            shifted_mfn = mfn;
800085fa:	5782                	lw	a5,32(sp)
800085fc:	d43e                	sw	a5,40(sp)
            while (shifted_mfn > max_mfn) {
800085fe:	a021                	j	80008606 <.L37>

80008600 <.L38>:
                shifted_mfn >>= 1;
80008600:	57a2                	lw	a5,40(sp)
80008602:	8385                	srli	a5,a5,0x1
80008604:	d43e                	sw	a5,40(sp)

80008606 <.L37>:
            while (shifted_mfn > max_mfn) {
80008606:	5722                	lw	a4,40(sp)
80008608:	47e2                	lw	a5,24(sp)
8000860a:	fee7ebe3          	bltu	a5,a4,80008600 <.L38>
            }
            scaled_denom = mfd / FREQ_1MHz;
8000860e:	4772                	lw	a4,28(sp)
80008610:	431be7b7          	lui	a5,0x431be
80008614:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008618:	02f737b3          	mulhu	a5,a4,a5
8000861c:	83c9                	srli	a5,a5,0x12
8000861e:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * shifted_mfn) / scaled_denom +  ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * (mfn - shifted_mfn)) / scaled_denom;
80008620:	5712                	lw	a4,36(sp)
80008622:	016e37b7          	lui	a5,0x16e3
80008626:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000862a:	02f706b3          	mul	a3,a4,a5
8000862e:	5722                	lw	a4,40(sp)
80008630:	87ba                	mv	a5,a4
80008632:	0786                	slli	a5,a5,0x1
80008634:	97ba                	add	a5,a5,a4
80008636:	078e                	slli	a5,a5,0x3
80008638:	873e                	mv	a4,a5
8000863a:	47d2                	lw	a5,20(sp)
8000863c:	02f757b3          	divu	a5,a4,a5
80008640:	96be                	add	a3,a3,a5
80008642:	5702                	lw	a4,32(sp)
80008644:	57a2                	lw	a5,40(sp)
80008646:	8f1d                	sub	a4,a4,a5
80008648:	87ba                	mv	a5,a4
8000864a:	0786                	slli	a5,a5,0x1
8000864c:	97ba                	add	a5,a5,a4
8000864e:	078e                	slli	a5,a5,0x3
80008650:	873e                	mv	a4,a5
80008652:	47d2                	lw	a5,20(sp)
80008654:	02f757b3          	divu	a5,a4,a5
80008658:	97b6                	add	a5,a5,a3
8000865a:	d63e                	sw	a5,44(sp)

8000865c <.L34>:
        }
    }
    return freq;
8000865c:	57b2                	lw	a5,44(sp)
}
8000865e:	853e                	mv	a0,a5
80008660:	50f2                	lw	ra,60(sp)
80008662:	6121                	addi	sp,sp,64
80008664:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_postdiv_freq_in_hz:

80008666 <pllctlv2_get_pll_postdiv_freq_in_hz>:

uint32_t pllctlv2_get_pll_postdiv_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll, pllctlv2_clk_t clk)
{
80008666:	7179                	addi	sp,sp,-48
80008668:	d606                	sw	ra,44(sp)
8000866a:	c62a                	sw	a0,12(sp)
8000866c:	87ae                	mv	a5,a1
8000866e:	8732                	mv	a4,a2
80008670:	00f105a3          	sb	a5,11(sp)
80008674:	87ba                	mv	a5,a4
80008676:	00f10523          	sb	a5,10(sp)
    uint32_t postdiv_freq = 0;
8000867a:	ce02                	sw	zero,28(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
8000867c:	47b2                	lw	a5,12(sp)
8000867e:	cba5                	beqz	a5,800086ee <.L41>
80008680:	00b14703          	lbu	a4,11(sp)
80008684:	4789                	li	a5,2
80008686:	06e7e463          	bltu	a5,a4,800086ee <.L41>

8000868a <.LBB4>:
        uint32_t postdiv = PLLCTLV2_PLL_DIV_DIV_GET(ptr->PLL[pll].DIV[clk]);
8000868a:	00b14683          	lbu	a3,11(sp)
8000868e:	00a14783          	lbu	a5,10(sp)
80008692:	4732                	lw	a4,12(sp)
80008694:	0696                	slli	a3,a3,0x5
80008696:	97b6                	add	a5,a5,a3
80008698:	03078793          	addi	a5,a5,48
8000869c:	078a                	slli	a5,a5,0x2
8000869e:	97ba                	add	a5,a5,a4
800086a0:	439c                	lw	a5,0(a5)
800086a2:	03f7f793          	andi	a5,a5,63
800086a6:	cc3e                	sw	a5,24(sp)
        uint32_t pll_freq = pllctlv2_get_pll_freq_in_hz(ptr, pll);
800086a8:	00b14783          	lbu	a5,11(sp)
800086ac:	85be                	mv	a1,a5
800086ae:	4532                	lw	a0,12(sp)
800086b0:	35ad                	jal	8000851a <pllctlv2_get_pll_freq_in_hz>
800086b2:	ca2a                	sw	a0,20(sp)
        postdiv_freq = (uint32_t) (pll_freq / (100 + postdiv * 100 / 5U) * 100);
800086b4:	4762                	lw	a4,24(sp)
800086b6:	87ba                	mv	a5,a4
800086b8:	078a                	slli	a5,a5,0x2
800086ba:	97ba                	add	a5,a5,a4
800086bc:	00279713          	slli	a4,a5,0x2
800086c0:	97ba                	add	a5,a5,a4
800086c2:	078a                	slli	a5,a5,0x2
800086c4:	873e                	mv	a4,a5
800086c6:	ccccd7b7          	lui	a5,0xccccd
800086ca:	ccd78793          	addi	a5,a5,-819 # cccccccd <__FLASH_segment_end__+0x4bcccccd>
800086ce:	02f737b3          	mulhu	a5,a4,a5
800086d2:	8389                	srli	a5,a5,0x2
800086d4:	06478793          	addi	a5,a5,100
800086d8:	4752                	lw	a4,20(sp)
800086da:	02f75733          	divu	a4,a4,a5
800086de:	87ba                	mv	a5,a4
800086e0:	078a                	slli	a5,a5,0x2
800086e2:	97ba                	add	a5,a5,a4
800086e4:	00279713          	slli	a4,a5,0x2
800086e8:	97ba                	add	a5,a5,a4
800086ea:	078a                	slli	a5,a5,0x2
800086ec:	ce3e                	sw	a5,28(sp)

800086ee <.L41>:
    }

    return postdiv_freq;
800086ee:	47f2                	lw	a5,28(sp)
}
800086f0:	853e                	mv	a0,a5
800086f2:	50b2                	lw	ra,44(sp)
800086f4:	6145                	addi	sp,sp,48
800086f6:	8082                	ret

Disassembly of section .text.adc16_get_channel_default_config:

800086f8 <adc16_get_channel_default_config>:

void adc16_get_channel_default_config(adc16_channel_config_t *config)
{
800086f8:	1141                	addi	sp,sp,-16
800086fa:	c62a                	sw	a0,12(sp)
    config->ch                 = 0;
800086fc:	47b2                	lw	a5,12(sp)
800086fe:	00078023          	sb	zero,0(a5)
    config->sample_cycle       = 10;
80008702:	47b2                	lw	a5,12(sp)
80008704:	4729                	li	a4,10
80008706:	c798                	sw	a4,8(a5)
    config->sample_cycle_shift = 0;
80008708:	47b2                	lw	a5,12(sp)
8000870a:	000783a3          	sb	zero,7(a5)
    config->thshdh             = 0xffff;
8000870e:	47b2                	lw	a5,12(sp)
80008710:	577d                	li	a4,-1
80008712:	00e79123          	sh	a4,2(a5)
    config->thshdl             = 0x0000;
80008716:	47b2                	lw	a5,12(sp)
80008718:	00079223          	sh	zero,4(a5)
    config->wdog_int_en        = false;
8000871c:	47b2                	lw	a5,12(sp)
8000871e:	00078323          	sb	zero,6(a5)
}
80008722:	0001                	nop
80008724:	0141                	addi	sp,sp,16
80008726:	8082                	ret

Disassembly of section .text.adc16_do_calibration:

80008728 <adc16_do_calibration>:

static hpm_stat_t adc16_do_calibration(ADC16_Type *ptr)
{
80008728:	7155                	addi	sp,sp,-208
8000872a:	c786                	sw	ra,204(sp)
8000872c:	c62a                	sw	a0,12(sp)
    uint64_t param64;
    uint32_t param32;
    uint32_t temp;

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
8000872e:	4532                	lw	a0,12(sp)
80008730:	6585                	lui	a1,0x1
80008732:	95aa                	add	a1,a1,a0
80008734:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008738:	89bd                	andi	a1,a1,15
8000873a:	db2e                	sw	a1,180(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000873c:	4532                	lw	a0,12(sp)
8000873e:	6585                	lui	a1,0x1
80008740:	95aa                	add	a1,a1,a0
80008742:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008746:	99c1                	andi	a1,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008748:	0015e513          	ori	a0,a1,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000874c:	4332                	lw	t1,12(sp)
8000874e:	6585                	lui	a1,0x1
80008750:	959a                	add	a1,a1,t1
80008752:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008756:	4532                	lw	a0,12(sp)
80008758:	6585                	lui	a1,0x1
8000875a:	95aa                	add	a1,a1,a0
8000875c:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008760:	6585                	lui	a1,0x1
80008762:	8d4d                	or	a0,a0,a1
80008764:	4332                	lw	t1,12(sp)
80008766:	6585                	lui	a1,0x1
80008768:	959a                	add	a1,a1,t1
8000876a:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
8000876e:	df02                	sw	zero,188(sp)
80008770:	a811                	j	80008784 <.L4>

80008772 <.L5>:
        adc16_params[i] = 0;
80008772:	557a                	lw	a0,188(sp)
80008774:	080c                	addi	a1,sp,16
80008776:	050a                	slli	a0,a0,0x2
80008778:	95aa                	add	a1,a1,a0
8000877a:	0005a023          	sw	zero,0(a1)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
8000877e:	55fa                	lw	a1,188(sp)
80008780:	0585                	addi	a1,a1,1
80008782:	df2e                	sw	a1,188(sp)

80008784 <.L4>:
80008784:	557a                	lw	a0,188(sp)
80008786:	02100593          	li	a1,33
8000878a:	fea5f4e3          	bgeu	a1,a0,80008772 <.L5>
    }

    /* Enable reg_en */
    /* Enable bandgap_en */
    ptr->ADC16_CONFIG0 |= ADC16_ADC16_CONFIG0_REG_EN_MASK
8000878e:	4532                	lw	a0,12(sp)
80008790:	6585                	lui	a1,0x1
80008792:	95aa                	add	a1,a1,a0
80008794:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008798:	018005b7          	lui	a1,0x1800
8000879c:	8d4d                	or	a0,a0,a1
8000879e:	4332                	lw	t1,12(sp)
800087a0:	6585                	lui	a1,0x1
800087a2:	959a                	add	a1,a1,t1
800087a4:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
                       |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK;

    /* Set cal_avg_cfg for 32 loops */
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
800087a8:	4532                	lw	a0,12(sp)
800087aa:	6585                	lui	a1,0x1
800087ac:	95aa                	add	a1,a1,a0
800087ae:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
800087b2:	ff9005b7          	lui	a1,0xff900
800087b6:	15fd                	addi	a1,a1,-1 # ff8fffff <__AHB_SRAM_segment_end__+0xf6f7fff>
800087b8:	8d6d                	and	a0,a0,a1
                       | ADC16_ADC16_CONFIG0_CAL_AVG_CFG_SET(5);
800087ba:	005005b7          	lui	a1,0x500
800087be:	8d4d                	or	a0,a0,a1
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
800087c0:	4332                	lw	t1,12(sp)
800087c2:	6585                	lui	a1,0x1
800087c4:	959a                	add	a1,a1,t1
800087c6:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Enable ahb_en */
    ptr->ADC_CFG0 |= ADC16_ADC_CFG0_ADC_AHB_EN_MASK | (1 << 2);
800087ca:	4532                	lw	a0,12(sp)
800087cc:	6585                	lui	a1,0x1
800087ce:	95aa                	add	a1,a1,a0
800087d0:	1085a503          	lw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>
800087d4:	200005b7          	lui	a1,0x20000
800087d8:	0591                	addi	a1,a1,4 # 20000004 <_extram_size+0x1e000004>
800087da:	8d4d                	or	a0,a0,a1
800087dc:	4332                	lw	t1,12(sp)
800087de:	6585                	lui	a1,0x1
800087e0:	959a                	add	a1,a1,t1
800087e2:	10a5a423          	sw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800087e6:	4532                	lw	a0,12(sp)
800087e8:	6585                	lui	a1,0x1
800087ea:	95aa                	add	a1,a1,a0
800087ec:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800087f0:	75fd                	lui	a1,0xfffff
800087f2:	15fd                	addi	a1,a1,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
800087f4:	8d6d                	and	a0,a0,a1
800087f6:	4332                	lw	t1,12(sp)
800087f8:	6585                	lui	a1,0x1
800087fa:	959a                	add	a1,a1,t1
800087fc:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008800:	4532                	lw	a0,12(sp)
80008802:	6585                	lui	a1,0x1
80008804:	95aa                	add	a1,a1,a0
80008806:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
8000880a:	ff05f513          	andi	a0,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
8000880e:	55da                	lw	a1,180(sp)
80008810:	89bd                	andi	a1,a1,15
80008812:	8d4d                	or	a0,a0,a1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008814:	4332                	lw	t1,12(sp)
80008816:	6585                	lui	a1,0x1
80008818:	959a                	add	a1,a1,t1
8000881a:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    for (j = 0; j < 4; j++) {
8000881e:	dd02                	sw	zero,184(sp)
80008820:	a841                	j	800088b0 <.L6>

80008822 <.L10>:
        /* Set startcal */
        ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_STARTCAL_MASK;
80008822:	4532                	lw	a0,12(sp)
80008824:	6585                	lui	a1,0x1
80008826:	95aa                	add	a1,a1,a0
80008828:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000882c:	0045e513          	ori	a0,a1,4
80008830:	4332                	lw	t1,12(sp)
80008832:	6585                	lui	a1,0x1
80008834:	959a                	add	a1,a1,t1
80008836:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Clear startcal */
        ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_STARTCAL_MASK;
8000883a:	4532                	lw	a0,12(sp)
8000883c:	6585                	lui	a1,0x1
8000883e:	95aa                	add	a1,a1,a0
80008840:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008844:	ffb5f513          	andi	a0,a1,-5
80008848:	4332                	lw	t1,12(sp)
8000884a:	6585                	lui	a1,0x1
8000884c:	959a                	add	a1,a1,t1
8000884e:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Polling calibration status */
        while (ADC16_ANA_STATUS_CALON_GET(ptr->ANA_STATUS)) {
80008852:	0001                	nop

80008854 <.L7>:
80008854:	4532                	lw	a0,12(sp)
80008856:	6585                	lui	a1,0x1
80008858:	95aa                	add	a1,a1,a0
8000885a:	2105a583          	lw	a1,528(a1) # 1210 <__NOR_CFG_OPTION_segment_size__+0x610>
8000885e:	0805f593          	andi	a1,a1,128
80008862:	f9ed                	bnez	a1,80008854 <.L7>
        }

        /* Read parameters */
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008864:	df02                	sw	zero,188(sp)
80008866:	a82d                	j	800088a0 <.L8>

80008868 <.L9>:
            adc16_params[i] += ADC16_ADC16_PARAMS_PARAM_VAL_GET(ptr->ADC16_PARAMS[i]);
80008868:	4532                	lw	a0,12(sp)
8000886a:	537a                	lw	t1,188(sp)
8000886c:	6585                	lui	a1,0x1
8000886e:	a0058593          	addi	a1,a1,-1536 # a00 <__ILM_segment_used_end__+0x476>
80008872:	959a                	add	a1,a1,t1
80008874:	0586                	slli	a1,a1,0x1
80008876:	95aa                	add	a1,a1,a0
80008878:	0005d583          	lhu	a1,0(a1)
8000887c:	0805c5b3          	zext.h	a1,a1
80008880:	832e                	mv	t1,a1
80008882:	557a                	lw	a0,188(sp)
80008884:	080c                	addi	a1,sp,16
80008886:	050a                	slli	a0,a0,0x2
80008888:	95aa                	add	a1,a1,a0
8000888a:	418c                	lw	a1,0(a1)
8000888c:	00b30533          	add	a0,t1,a1
80008890:	537a                	lw	t1,188(sp)
80008892:	080c                	addi	a1,sp,16
80008894:	030a                	slli	t1,t1,0x2
80008896:	959a                	add	a1,a1,t1
80008898:	c188                	sw	a0,0(a1)
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
8000889a:	55fa                	lw	a1,188(sp)
8000889c:	0585                	addi	a1,a1,1
8000889e:	df2e                	sw	a1,188(sp)

800088a0 <.L8>:
800088a0:	557a                	lw	a0,188(sp)
800088a2:	02100593          	li	a1,33
800088a6:	fca5f1e3          	bgeu	a1,a0,80008868 <.L9>
    for (j = 0; j < 4; j++) {
800088aa:	55ea                	lw	a1,184(sp)
800088ac:	0585                	addi	a1,a1,1
800088ae:	dd2e                	sw	a1,184(sp)

800088b0 <.L6>:
800088b0:	556a                	lw	a0,184(sp)
800088b2:	458d                	li	a1,3
800088b4:	f6a5f7e3          	bgeu	a1,a0,80008822 <.L10>
        }
    }

    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] -= 0x800;
800088b8:	45da                	lw	a1,148(sp)
800088ba:	80058593          	addi	a1,a1,-2048
800088be:	cb2e                	sw	a1,148(sp)
    param01 = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] - adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
800088c0:	454a                	lw	a0,144(sp)
800088c2:	45da                	lw	a1,148(sp)
800088c4:	40b505b3          	sub	a1,a0,a1
800088c8:	d92e                	sw	a1,176(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
800088ca:	4542                	lw	a0,16(sp)
                                                    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
800088cc:	45da                	lw	a1,148(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
800088ce:	40b505b3          	sub	a1,a0,a1
800088d2:	c92e                	sw	a1,144(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] = 0;
800088d4:	c802                	sw	zero,16(sp)

    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
800088d6:	4585                	li	a1,1
800088d8:	df2e                	sw	a1,188(sp)
800088da:	a815                	j	8000890e <.L11>

800088dc <.L12>:
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
800088dc:	454a                	lw	a0,144(sp)
800088de:	537a                	lw	t1,188(sp)
800088e0:	080c                	addi	a1,sp,16
800088e2:	030a                	slli	t1,t1,0x2
800088e4:	959a                	add	a1,a1,t1
800088e6:	418c                	lw	a1,0(a1)
800088e8:	952e                	add	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
800088ea:	45da                	lw	a1,148(sp)
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
800088ec:	8d0d                	sub	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
800088ee:	55fa                	lw	a1,188(sp)
800088f0:	fff58313          	addi	t1,a1,-1
800088f4:	080c                	addi	a1,sp,16
800088f6:	030a                	slli	t1,t1,0x2
800088f8:	959a                	add	a1,a1,t1
800088fa:	418c                	lw	a1,0(a1)
800088fc:	952e                	add	a0,a0,a1
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
800088fe:	537a                	lw	t1,188(sp)
80008900:	080c                	addi	a1,sp,16
80008902:	030a                	slli	t1,t1,0x2
80008904:	959a                	add	a1,a1,t1
80008906:	c188                	sw	a0,0(a1)
    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
80008908:	55fa                	lw	a1,188(sp)
8000890a:	0585                	addi	a1,a1,1
8000890c:	df2e                	sw	a1,188(sp)

8000890e <.L11>:
8000890e:	557a                	lw	a0,188(sp)
80008910:	45fd                	li	a1,31
80008912:	fca5f5e3          	bgeu	a1,a0,800088dc <.L12>
    }

    param02 = (param01 + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA31] + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32]) >> 6;
80008916:	453a                	lw	a0,140(sp)
80008918:	55ca                	lw	a1,176(sp)
8000891a:	952e                	add	a0,a0,a1
8000891c:	45ca                	lw	a1,144(sp)
8000891e:	95aa                	add	a1,a1,a0
80008920:	8199                	srli	a1,a1,0x6
80008922:	d72e                	sw	a1,172(sp)
    param64 = 0x10000ll * param02;
80008924:	55ba                	lw	a1,172(sp)
80008926:	862e                	mv	a2,a1
80008928:	4681                	li	a3,0
8000892a:	01065593          	srli	a1,a2,0x10
8000892e:	01069793          	slli	a5,a3,0x10
80008932:	8fcd                	or	a5,a5,a1
80008934:	01061713          	slli	a4,a2,0x10
80008938:	d13a                	sw	a4,160(sp)
8000893a:	d33e                	sw	a5,164(sp)
    param64 = param64 / (0x20000 - param02 / 2);
8000893c:	57ba                	lw	a5,172(sp)
8000893e:	8385                	srli	a5,a5,0x1
80008940:	00020737          	lui	a4,0x20
80008944:	40f707b3          	sub	a5,a4,a5
80008948:	883e                	mv	a6,a5
8000894a:	4881                	li	a7,0
8000894c:	8642                	mv	a2,a6
8000894e:	86c6                	mv	a3,a7
80008950:	550a                	lw	a0,160(sp)
80008952:	559a                	lw	a1,164(sp)
80008954:	1cf000ef          	jal	80009322 <__udivdi3>
80008958:	872a                	mv	a4,a0
8000895a:	87ae                	mv	a5,a1
8000895c:	d13a                	sw	a4,160(sp)
8000895e:	d33e                	sw	a5,164(sp)
    param32 = (uint32_t)param64;
80008960:	578a                	lw	a5,160(sp)
80008962:	cf3e                	sw	a5,156(sp)

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008964:	df02                	sw	zero,188(sp)
80008966:	a005                	j	80008986 <.L13>

80008968 <.L14>:
        adc16_params[i] >>= 6;
80008968:	577a                	lw	a4,188(sp)
8000896a:	081c                	addi	a5,sp,16
8000896c:	070a                	slli	a4,a4,0x2
8000896e:	97ba                	add	a5,a5,a4
80008970:	439c                	lw	a5,0(a5)
80008972:	0067d713          	srli	a4,a5,0x6
80008976:	56fa                	lw	a3,188(sp)
80008978:	081c                	addi	a5,sp,16
8000897a:	068a                	slli	a3,a3,0x2
8000897c:	97b6                	add	a5,a5,a3
8000897e:	c398                	sw	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008980:	57fa                	lw	a5,188(sp)
80008982:	0785                	addi	a5,a5,1
80008984:	df3e                	sw	a5,188(sp)

80008986 <.L13>:
80008986:	577a                	lw	a4,188(sp)
80008988:	02100793          	li	a5,33
8000898c:	fce7fee3          	bgeu	a5,a4,80008968 <.L14>
    }

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008990:	4732                	lw	a4,12(sp)
80008992:	6785                	lui	a5,0x1
80008994:	97ba                	add	a5,a5,a4
80008996:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000899a:	6785                	lui	a5,0x1
8000899c:	8f5d                	or	a4,a4,a5
8000899e:	46b2                	lw	a3,12(sp)
800089a0:	6785                	lui	a5,0x1
800089a2:	97b6                	add	a5,a5,a3
800089a4:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800089a8:	4732                	lw	a4,12(sp)
800089aa:	6785                	lui	a5,0x1
800089ac:	97ba                	add	a5,a5,a4
800089ae:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800089b2:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
800089b4:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800089b8:	46b2                	lw	a3,12(sp)
800089ba:	6785                	lui	a5,0x1
800089bc:	97b6                	add	a5,a5,a3
800089be:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Write parameters */
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
800089c2:	df02                	sw	zero,188(sp)
800089c4:	a02d                	j	800089ee <.L15>

800089c6 <.L16>:
        ptr->ADC16_PARAMS[i] = (uint16_t)(adc16_params[i]);
800089c6:	577a                	lw	a4,188(sp)
800089c8:	081c                	addi	a5,sp,16
800089ca:	070a                	slli	a4,a4,0x2
800089cc:	97ba                	add	a5,a5,a4
800089ce:	439c                	lw	a5,0(a5)
800089d0:	0807c733          	zext.h	a4,a5
800089d4:	46b2                	lw	a3,12(sp)
800089d6:	567a                	lw	a2,188(sp)
800089d8:	6785                	lui	a5,0x1
800089da:	a0078793          	addi	a5,a5,-1536 # a00 <__ILM_segment_used_end__+0x476>
800089de:	97b2                	add	a5,a5,a2
800089e0:	0786                	slli	a5,a5,0x1
800089e2:	97b6                	add	a5,a5,a3
800089e4:	00e79023          	sh	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
800089e8:	57fa                	lw	a5,188(sp)
800089ea:	0785                	addi	a5,a5,1
800089ec:	df3e                	sw	a5,188(sp)

800089ee <.L15>:
800089ee:	577a                	lw	a4,188(sp)
800089f0:	02100793          	li	a5,33
800089f4:	fce7f9e3          	bgeu	a5,a4,800089c6 <.L16>
    }

    /* Set ADC16 Config0 */
    temp = ptr->ADC16_CONFIG0;
800089f8:	4732                	lw	a4,12(sp)
800089fa:	6785                	lui	a5,0x1
800089fc:	97ba                	add	a5,a5,a4
800089fe:	4447a783          	lw	a5,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008a02:	cd3e                	sw	a5,152(sp)

    temp &= ~(ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK | ADC16_ADC16_CONFIG0_CONV_PARAM_MASK);
80008a04:	476a                	lw	a4,152(sp)
80008a06:	ff8fc7b7          	lui	a5,0xff8fc
80008a0a:	8ff9                	and	a5,a5,a4
80008a0c:	cd3e                	sw	a5,152(sp)

    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
         |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK
         |  ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK
         |  ADC16_ADC16_CONFIG0_CONV_PARAM_SET(param32);
80008a0e:	477a                	lw	a4,156(sp)
80008a10:	6791                	lui	a5,0x4
80008a12:	17fd                	addi	a5,a5,-1 # 3fff <__BOOT_HEADER_segment_size__+0x1fff>
80008a14:	8f7d                	and	a4,a4,a5
    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
80008a16:	47ea                	lw	a5,152(sp)
80008a18:	8f5d                	or	a4,a4,a5
80008a1a:	01f007b7          	lui	a5,0x1f00
80008a1e:	8fd9                	or	a5,a5,a4
80008a20:	cd3e                	sw	a5,152(sp)

    ptr->ADC16_CONFIG0 = temp;
80008a22:	4732                	lw	a4,12(sp)
80008a24:	6785                	lui	a5,0x1
80008a26:	97ba                	add	a5,a5,a4
80008a28:	476a                	lw	a4,152(sp)
80008a2a:	44e7a223          	sw	a4,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a2e:	4732                	lw	a4,12(sp)
80008a30:	6785                	lui	a5,0x1
80008a32:	97ba                	add	a5,a5,a4
80008a34:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008a38:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008a3c:	57da                	lw	a5,180(sp)
80008a3e:	8bbd                	andi	a5,a5,15
80008a40:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008a42:	46b2                	lw	a3,12(sp)
80008a44:	6785                	lui	a5,0x1
80008a46:	97b6                	add	a5,a5,a3
80008a48:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008a4c:	4732                	lw	a4,12(sp)
80008a4e:	6785                	lui	a5,0x1
80008a50:	97ba                	add	a5,a5,a4
80008a52:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008a56:	77fd                	lui	a5,0xfffff
80008a58:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008a5a:	8f7d                	and	a4,a4,a5
80008a5c:	46b2                	lw	a3,12(sp)
80008a5e:	6785                	lui	a5,0x1
80008a60:	97b6                	add	a5,a5,a3
80008a62:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    return status_success;
80008a66:	4781                	li	a5,0
}
80008a68:	853e                	mv	a0,a5
80008a6a:	40be                	lw	ra,204(sp)
80008a6c:	6169                	addi	sp,sp,208
80008a6e:	8082                	ret

Disassembly of section .text.adc16_init:

80008a70 <adc16_init>:

    return status_success;
}

hpm_stat_t adc16_init(ADC16_Type *ptr, adc16_config_t *config)
{
80008a70:	7179                	addi	sp,sp,-48
80008a72:	d606                	sw	ra,44(sp)
80008a74:	c62a                	sw	a0,12(sp)
80008a76:	c42e                	sw	a1,8(sp)
    uint32_t clk_div_temp;

    /* Set convert clock number and clock period */
    if (config->adc_clk_div - 1 > ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)  {
80008a78:	47a2                	lw	a5,8(sp)
80008a7a:	43dc                	lw	a5,4(a5)
80008a7c:	fff78713          	addi	a4,a5,-1
80008a80:	47bd                	li	a5,15
80008a82:	00e7f463          	bgeu	a5,a4,80008a8a <.L21>
        return status_invalid_argument;
80008a86:	4789                	li	a5,2
80008a88:	a21d                	j	80008bae <.L22>

80008a8a <.L21>:
    }

    /* Set ADC minimum conversion cycle and ADC clock divider */
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80008a8a:	47a2                	lw	a5,8(sp)
80008a8c:	0007c783          	lbu	a5,0(a5)
80008a90:	0792                	slli	a5,a5,0x4
80008a92:	1f07f713          	andi	a4,a5,496
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(config->adc_clk_div - 1);
80008a96:	47a2                	lw	a5,8(sp)
80008a98:	43dc                	lw	a5,4(a5)
80008a9a:	17fd                	addi	a5,a5,-1
80008a9c:	8bbd                	andi	a5,a5,15
80008a9e:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80008aa0:	46b2                	lw	a3,12(sp)
80008aa2:	6785                	lui	a5,0x1
80008aa4:	97b6                	add	a5,a5,a3
80008aa6:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Set ahb_en */
    /* Set the duration of the conversion */
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80008aaa:	47a2                	lw	a5,8(sp)
80008aac:	00a7c783          	lbu	a5,10(a5)
80008ab0:	01f79713          	slli	a4,a5,0x1f
                  | ADC16_ADC_CFG0_ADC_AHB_EN_SET(config->adc_ahb_en)
80008ab4:	47a2                	lw	a5,8(sp)
80008ab6:	00b7c783          	lbu	a5,11(a5)
80008aba:	01d79693          	slli	a3,a5,0x1d
80008abe:	200007b7          	lui	a5,0x20000
80008ac2:	8ff5                	and	a5,a5,a3
80008ac4:	8fd9                	or	a5,a5,a4
                  | ADC16_ADC_CFG0_PORT3_REALTIME_SET(config->port3_realtime);
80008ac6:	4722                	lw	a4,8(sp)
80008ac8:	00874703          	lbu	a4,8(a4) # 20008 <__AHB_SRAM_segment_size__+0x18008>
80008acc:	8f5d                	or	a4,a4,a5
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80008ace:	46b2                	lw	a3,12(sp)
80008ad0:	6785                	lui	a5,0x1
80008ad2:	97b6                	add	a5,a5,a3
80008ad4:	10e7a423          	sw	a4,264(a5) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Set wait_dis */
    ptr->BUF_CFG0 = ADC16_BUF_CFG0_WAIT_DIS_SET(config->wait_dis);
80008ad8:	47a2                	lw	a5,8(sp)
80008ada:	0097c783          	lbu	a5,9(a5)
80008ade:	873e                	mv	a4,a5
80008ae0:	47b2                	lw	a5,12(sp)
80008ae2:	50e7a023          	sw	a4,1280(a5)

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
80008ae6:	4732                	lw	a4,12(sp)
80008ae8:	6785                	lui	a5,0x1
80008aea:	97ba                	add	a5,a5,a4
80008aec:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008af0:	8bbd                	andi	a5,a5,15
80008af2:	ce3e                	sw	a5,28(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008af4:	4732                	lw	a4,12(sp)
80008af6:	6785                	lui	a5,0x1
80008af8:	97ba                	add	a5,a5,a4
80008afa:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008afe:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008b00:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b04:	46b2                	lw	a3,12(sp)
80008b06:	6785                	lui	a5,0x1
80008b08:	97b6                	add	a5,a5,a3
80008b0a:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008b0e:	4732                	lw	a4,12(sp)
80008b10:	6785                	lui	a5,0x1
80008b12:	97ba                	add	a5,a5,a4
80008b14:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008b18:	6785                	lui	a5,0x1
80008b1a:	8f5d                	or	a4,a4,a5
80008b1c:	46b2                	lw	a3,12(sp)
80008b1e:	6785                	lui	a5,0x1
80008b20:	97b6                	add	a5,a5,a3
80008b22:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Set end count */
    ptr->ADC16_CONFIG1 &= ~ADC16_ADC16_CONFIG1_COV_END_CNT_MASK;
80008b26:	4732                	lw	a4,12(sp)
80008b28:	6785                	lui	a5,0x1
80008b2a:	97ba                	add	a5,a5,a4
80008b2c:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80008b30:	77f9                	lui	a5,0xffffe
80008b32:	0ff78793          	addi	a5,a5,255 # ffffe0ff <__AHB_SRAM_segment_end__+0xfdf60ff>
80008b36:	8f7d                	and	a4,a4,a5
80008b38:	46b2                	lw	a3,12(sp)
80008b3a:	6785                	lui	a5,0x1
80008b3c:	97b6                	add	a5,a5,a3
80008b3e:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
    ptr->ADC16_CONFIG1 |= ADC16_ADC16_CONFIG1_COV_END_CNT_SET(ADC16_SOC_MAX_CONV_CLK_NUM - config->res + 1);
80008b42:	4732                	lw	a4,12(sp)
80008b44:	6785                	lui	a5,0x1
80008b46:	97ba                	add	a5,a5,a4
80008b48:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80008b4c:	47a2                	lw	a5,8(sp)
80008b4e:	0007c783          	lbu	a5,0(a5)
80008b52:	86be                	mv	a3,a5
80008b54:	47d9                	li	a5,22
80008b56:	8f95                	sub	a5,a5,a3
80008b58:	00879693          	slli	a3,a5,0x8
80008b5c:	6789                	lui	a5,0x2
80008b5e:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80008b62:	8ff5                	and	a5,a5,a3
80008b64:	8f5d                	or	a4,a4,a5
80008b66:	46b2                	lw	a3,12(sp)
80008b68:	6785                	lui	a5,0x1
80008b6a:	97b6                	add	a5,a5,a3
80008b6c:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008b70:	4732                	lw	a4,12(sp)
80008b72:	6785                	lui	a5,0x1
80008b74:	97ba                	add	a5,a5,a4
80008b76:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008b7a:	77fd                	lui	a5,0xfffff
80008b7c:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008b7e:	8f7d                	and	a4,a4,a5
80008b80:	46b2                	lw	a3,12(sp)
80008b82:	6785                	lui	a5,0x1
80008b84:	97b6                	add	a5,a5,a3
80008b86:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b8a:	4732                	lw	a4,12(sp)
80008b8c:	6785                	lui	a5,0x1
80008b8e:	97ba                	add	a5,a5,a4
80008b90:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008b94:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008b98:	47f2                	lw	a5,28(sp)
80008b9a:	8bbd                	andi	a5,a5,15
80008b9c:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008b9e:	46b2                	lw	a3,12(sp)
80008ba0:	6785                	lui	a5,0x1
80008ba2:	97b6                	add	a5,a5,a3
80008ba4:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Do a calibration */
    adc16_do_calibration(ptr);
80008ba8:	4532                	lw	a0,12(sp)
80008baa:	3ebd                	jal	80008728 <adc16_do_calibration>

    return status_success;
80008bac:	4781                	li	a5,0

80008bae <.L22>:
}
80008bae:	853e                	mv	a0,a5
80008bb0:	50b2                	lw	ra,44(sp)
80008bb2:	6145                	addi	sp,sp,48
80008bb4:	8082                	ret

Disassembly of section .text.adc16_init_channel:

80008bb6 <adc16_init_channel>:

hpm_stat_t adc16_init_channel(ADC16_Type *ptr, adc16_channel_config_t *config)
{
80008bb6:	1141                	addi	sp,sp,-16
80008bb8:	c62a                	sw	a0,12(sp)
80008bba:	c42e                	sw	a1,8(sp)
    /* Check the specified channel number */
    if (ADC16_IS_CHANNEL_INVALID(config->ch)) {
80008bbc:	47a2                	lw	a5,8(sp)
80008bbe:	0007c703          	lbu	a4,0(a5)
80008bc2:	47bd                	li	a5,15
80008bc4:	00e7f463          	bgeu	a5,a4,80008bcc <.L24>
        return status_invalid_argument;
80008bc8:	4789                	li	a5,2
80008bca:	a849                	j	80008c5c <.L25>

80008bcc <.L24>:
    }

    /* Check sample cycle */
    if (ADC16_IS_CHANNEL_SAMPLE_CYCLE_INVALID(config->sample_cycle)) {
80008bcc:	47a2                	lw	a5,8(sp)
80008bce:	479c                	lw	a5,8(a5)
80008bd0:	e399                	bnez	a5,80008bd6 <.L26>
        return status_invalid_argument;
80008bd2:	4789                	li	a5,2
80008bd4:	a061                	j	80008c5c <.L25>

80008bd6 <.L26>:
    }

    /* Set warning threshold */
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008bd6:	47a2                	lw	a5,8(sp)
80008bd8:	0027d783          	lhu	a5,2(a5)
80008bdc:	07c2                	slli	a5,a5,0x10
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80008bde:	4722                	lw	a4,8(sp)
80008be0:	00475703          	lhu	a4,4(a4)
80008be4:	86ba                	mv	a3,a4
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008be6:	4722                	lw	a4,8(sp)
80008be8:	00074703          	lbu	a4,0(a4)
80008bec:	863a                	mv	a2,a4
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80008bee:	00d7e733          	or	a4,a5,a3
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80008bf2:	46b2                	lw	a3,12(sp)
80008bf4:	0c060793          	addi	a5,a2,192
80008bf8:	0792                	slli	a5,a5,0x4
80008bfa:	97b6                	add	a5,a5,a3
80008bfc:	c3d8                	sw	a4,4(a5)

    /* Set ADC sample cycles multiple */
    /* Set ADC sample cycles */
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008bfe:	47a2                	lw	a5,8(sp)
80008c00:	0077c783          	lbu	a5,7(a5)
80008c04:	00979713          	slli	a4,a5,0x9
80008c08:	6785                	lui	a5,0x1
80008c0a:	e0078793          	addi	a5,a5,-512 # e00 <__NOR_CFG_OPTION_segment_size__+0x200>
80008c0e:	8f7d                	and	a4,a4,a5
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80008c10:	47a2                	lw	a5,8(sp)
80008c12:	479c                	lw	a5,8(a5)
80008c14:	1ff7f793          	andi	a5,a5,511
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c18:	46a2                	lw	a3,8(sp)
80008c1a:	0006c683          	lbu	a3,0(a3)
80008c1e:	8636                	mv	a2,a3
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80008c20:	8f5d                	or	a4,a4,a5
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80008c22:	46b2                	lw	a3,12(sp)
80008c24:	40060793          	addi	a5,a2,1024
80008c28:	078a                	slli	a5,a5,0x2
80008c2a:	97b6                	add	a5,a5,a3
80008c2c:	c398                	sw	a4,0(a5)

    /* Enable watchdog interrupt */
    if (config->wdog_int_en) {
80008c2e:	47a2                	lw	a5,8(sp)
80008c30:	0067c783          	lbu	a5,6(a5)
80008c34:	c39d                	beqz	a5,80008c5a <.L27>
        ptr->INT_EN |= 1 << config->ch;
80008c36:	4732                	lw	a4,12(sp)
80008c38:	6785                	lui	a5,0x1
80008c3a:	97ba                	add	a5,a5,a4
80008c3c:	1147a783          	lw	a5,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
80008c40:	4722                	lw	a4,8(sp)
80008c42:	00074703          	lbu	a4,0(a4)
80008c46:	86ba                	mv	a3,a4
80008c48:	4705                	li	a4,1
80008c4a:	00d71733          	sll	a4,a4,a3
80008c4e:	8f5d                	or	a4,a4,a5
80008c50:	46b2                	lw	a3,12(sp)
80008c52:	6785                	lui	a5,0x1
80008c54:	97b6                	add	a5,a5,a3
80008c56:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>

80008c5a <.L27>:
    }

    return status_success;
80008c5a:	4781                	li	a5,0

80008c5c <.L25>:
}
80008c5c:	853e                	mv	a0,a5
80008c5e:	0141                	addi	sp,sp,16
80008c60:	8082                	ret

Disassembly of section .text.adc16_set_pmt_config:

80008c62 <adc16_set_pmt_config>:

    return status_success;
}

hpm_stat_t adc16_set_pmt_config(ADC16_Type *ptr, adc16_pmt_config_t *config)
{
80008c62:	1101                	addi	sp,sp,-32
80008c64:	c62a                	sw	a0,12(sp)
80008c66:	c42e                	sw	a1,8(sp)
    uint32_t temp = 0;
80008c68:	ce02                	sw	zero,28(sp)

    /* Check the specified trigger length */
    if (ADC16_IS_TRIG_LEN_INVLAID(config->trig_len)) {
80008c6a:	47a2                	lw	a5,8(sp)
80008c6c:	0097c703          	lbu	a4,9(a5)
80008c70:	4791                	li	a5,4
80008c72:	00e7f463          	bgeu	a5,a4,80008c7a <.L60>
        return status_invalid_argument;
80008c76:	4789                	li	a5,2
80008c78:	a851                	j	80008d0c <.L61>

80008c7a <.L60>:
    }

    /* Check the trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(config->trig_ch)) {
80008c7a:	47a2                	lw	a5,8(sp)
80008c7c:	0087c703          	lbu	a4,8(a5)
80008c80:	47ad                	li	a5,11
80008c82:	00e7f463          	bgeu	a5,a4,80008c8a <.L62>
        return status_invalid_argument;
80008c86:	4789                	li	a5,2
80008c88:	a051                	j	80008d0c <.L61>

80008c8a <.L62>:
    }

    temp |= ADC16_CONFIG_TRIG_LEN_SET(config->trig_len - 1);
80008c8a:	47a2                	lw	a5,8(sp)
80008c8c:	0097c783          	lbu	a5,9(a5)
80008c90:	17fd                	addi	a5,a5,-1
80008c92:	07fa                	slli	a5,a5,0x1e
80008c94:	4772                	lw	a4,28(sp)
80008c96:	8fd9                	or	a5,a5,a4
80008c98:	ce3e                	sw	a5,28(sp)

80008c9a <.LBB3>:

    for (int i = 0; i < config->trig_len; i++) {
80008c9a:	cc02                	sw	zero,24(sp)
80008c9c:	a881                	j	80008cec <.L63>

80008c9e <.L65>:
        if (ADC16_IS_CHANNEL_INVALID(config->adc_ch[i])) {
80008c9e:	4722                	lw	a4,8(sp)
80008ca0:	47e2                	lw	a5,24(sp)
80008ca2:	97ba                	add	a5,a5,a4
80008ca4:	0047c703          	lbu	a4,4(a5)
80008ca8:	47bd                	li	a5,15
80008caa:	00e7f463          	bgeu	a5,a4,80008cb2 <.L64>
            return status_invalid_argument;
80008cae:	4789                	li	a5,2
80008cb0:	a8b1                	j	80008d0c <.L61>

80008cb2 <.L64>:
        }

        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80008cb2:	4722                	lw	a4,8(sp)
80008cb4:	47e2                	lw	a5,24(sp)
80008cb6:	97ba                	add	a5,a5,a4
80008cb8:	0007c783          	lbu	a5,0(a5)
80008cbc:	873e                	mv	a4,a5
80008cbe:	47e2                	lw	a5,24(sp)
80008cc0:	078e                	slli	a5,a5,0x3
80008cc2:	0795                	addi	a5,a5,5
80008cc4:	00f71733          	sll	a4,a4,a5
             |  config->adc_ch[i] << (ADC16_CONFIG_CHAN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE);
80008cc8:	46a2                	lw	a3,8(sp)
80008cca:	47e2                	lw	a5,24(sp)
80008ccc:	97b6                	add	a5,a5,a3
80008cce:	0047c783          	lbu	a5,4(a5)
80008cd2:	86be                	mv	a3,a5
80008cd4:	47e2                	lw	a5,24(sp)
80008cd6:	078e                	slli	a5,a5,0x3
80008cd8:	00f697b3          	sll	a5,a3,a5
80008cdc:	8fd9                	or	a5,a5,a4
80008cde:	873e                	mv	a4,a5
        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80008ce0:	47f2                	lw	a5,28(sp)
80008ce2:	8fd9                	or	a5,a5,a4
80008ce4:	ce3e                	sw	a5,28(sp)
    for (int i = 0; i < config->trig_len; i++) {
80008ce6:	47e2                	lw	a5,24(sp)
80008ce8:	0785                	addi	a5,a5,1
80008cea:	cc3e                	sw	a5,24(sp)

80008cec <.L63>:
80008cec:	47a2                	lw	a5,8(sp)
80008cee:	0097c783          	lbu	a5,9(a5)
80008cf2:	873e                	mv	a4,a5
80008cf4:	47e2                	lw	a5,24(sp)
80008cf6:	fae7c4e3          	blt	a5,a4,80008c9e <.L65>

80008cfa <.LBE3>:
    }

    ptr->CONFIG[config->trig_ch] = temp;
80008cfa:	47a2                	lw	a5,8(sp)
80008cfc:	0087c783          	lbu	a5,8(a5)
80008d00:	4732                	lw	a4,12(sp)
80008d02:	078a                	slli	a5,a5,0x2
80008d04:	97ba                	add	a5,a5,a4
80008d06:	4772                	lw	a4,28(sp)
80008d08:	c398                	sw	a4,0(a5)

    return status_success;
80008d0a:	4781                	li	a5,0

80008d0c <.L61>:
}
80008d0c:	853e                	mv	a0,a5
80008d0e:	6105                	addi	sp,sp,32
80008d10:	8082                	ret

Disassembly of section .text.adc16_enable_pmt_queue:

80008d12 <adc16_enable_pmt_queue>:
    return status_success;
#endif
}

hpm_stat_t adc16_enable_pmt_queue(ADC16_Type *ptr, uint8_t trig_ch)
{
80008d12:	1141                	addi	sp,sp,-16
80008d14:	c62a                	sw	a0,12(sp)
80008d16:	87ae                	mv	a5,a1
80008d18:	00f105a3          	sb	a5,11(sp)
    (void) ptr;
    /* Check the specified trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(trig_ch)) {
80008d1c:	00b14703          	lbu	a4,11(sp)
80008d20:	47ad                	li	a5,11
80008d22:	00e7f463          	bgeu	a5,a4,80008d2a <.L70>
        return status_invalid_argument;
80008d26:	4789                	li	a5,2
80008d28:	a005                	j	80008d48 <.L71>

80008d2a <.L70>:
    }

#if defined(ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT) && ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT
    /* Set queue enable control */
    ptr->CONFIG[trig_ch] |= ADC16_CONFIG_QUEUE_EN_MASK;
80008d2a:	00b14783          	lbu	a5,11(sp)
80008d2e:	4732                	lw	a4,12(sp)
80008d30:	078a                	slli	a5,a5,0x2
80008d32:	97ba                	add	a5,a5,a4
80008d34:	4398                	lw	a4,0(a5)
80008d36:	00b14783          	lbu	a5,11(sp)
80008d3a:	04076713          	ori	a4,a4,64
80008d3e:	46b2                	lw	a3,12(sp)
80008d40:	078a                	slli	a5,a5,0x2
80008d42:	97b6                	add	a5,a5,a3
80008d44:	c398                	sw	a4,0(a5)
#endif

    return status_success;
80008d46:	4781                	li	a5,0

80008d48 <.L71>:
}
80008d48:	853e                	mv	a0,a5
80008d4a:	0141                	addi	sp,sp,16
80008d4c:	8082                	ret

Disassembly of section .text.pcfg_dcdc_set_voltage:

80008d4e <pcfg_dcdc_set_voltage>:
{
80008d4e:	1101                	addi	sp,sp,-32
80008d50:	c62a                	sw	a0,12(sp)
80008d52:	87ae                	mv	a5,a1
80008d54:	00f11523          	sh	a5,10(sp)
    hpm_stat_t stat = status_success;
80008d58:	ce02                	sw	zero,28(sp)
    if ((mv < PCFG_SOC_DCDC_MIN_VOLTAGE_IN_MV) || (mv > PCFG_SOC_DCDC_MAX_VOLTAGE_IN_MV)) {
80008d5a:	00a15703          	lhu	a4,10(sp)
80008d5e:	25700793          	li	a5,599
80008d62:	00e7f863          	bgeu	a5,a4,80008d72 <.L26>
80008d66:	00a15703          	lhu	a4,10(sp)
80008d6a:	55f00793          	li	a5,1375
80008d6e:	00e7f463          	bgeu	a5,a4,80008d76 <.L27>

80008d72 <.L26>:
        return status_invalid_argument;
80008d72:	4789                	li	a5,2
80008d74:	a831                	j	80008d90 <.L28>

80008d76 <.L27>:
    ptr->DCDC_MODE = (ptr->DCDC_MODE & ~PCFG_DCDC_MODE_VOLT_MASK) | PCFG_DCDC_MODE_VOLT_SET(mv);
80008d76:	47b2                	lw	a5,12(sp)
80008d78:	4b98                	lw	a4,16(a5)
80008d7a:	77fd                	lui	a5,0xfffff
80008d7c:	8f7d                	and	a4,a4,a5
80008d7e:	00a15683          	lhu	a3,10(sp)
80008d82:	6785                	lui	a5,0x1
80008d84:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80008d86:	8ff5                	and	a5,a5,a3
80008d88:	8f5d                	or	a4,a4,a5
80008d8a:	47b2                	lw	a5,12(sp)
80008d8c:	cb98                	sw	a4,16(a5)
    return stat;
80008d8e:	47f2                	lw	a5,28(sp)

80008d90 <.L28>:
}
80008d90:	853e                	mv	a0,a5
80008d92:	6105                	addi	sp,sp,32
80008d94:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_counter_mode:

80008d96 <qeiv2_config_z_phase_counter_mode>:
{
80008d96:	1141                	addi	sp,sp,-16
80008d98:	c62a                	sw	a0,12(sp)
80008d9a:	87ae                	mv	a5,a1
80008d9c:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ZCNTCFG_MASK) | QEIV2_CR_ZCNTCFG_SET(mode);
80008da0:	47b2                	lw	a5,12(sp)
80008da2:	4398                	lw	a4,0(a5)
80008da4:	ffc007b7          	lui	a5,0xffc00
80008da8:	17fd                	addi	a5,a5,-1 # ffbfffff <__AHB_SRAM_segment_end__+0xf9f7fff>
80008daa:	8f7d                	and	a4,a4,a5
80008dac:	00b14783          	lbu	a5,11(sp)
80008db0:	01679693          	slli	a3,a5,0x16
80008db4:	004007b7          	lui	a5,0x400
80008db8:	8ff5                	and	a5,a5,a3
80008dba:	8f5d                	or	a4,a4,a5
80008dbc:	47b2                	lw	a5,12(sp)
80008dbe:	c398                	sw	a4,0(a5)
}
80008dc0:	0001                	nop
80008dc2:	0141                	addi	sp,sp,16
80008dc4:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_calibration:

80008dc6 <qeiv2_config_z_phase_calibration>:
{
80008dc6:	1101                	addi	sp,sp,-32
80008dc8:	c62a                	sw	a0,12(sp)
80008dca:	c42e                	sw	a1,8(sp)
80008dcc:	87b2                	mv	a5,a2
80008dce:	8736                	mv	a4,a3
80008dd0:	00f103a3          	sb	a5,7(sp)
80008dd4:	87ba                	mv	a5,a4
80008dd6:	00f10323          	sb	a5,6(sp)
    uint32_t tmp = qeiv2_x->CR;
80008dda:	47b2                	lw	a5,12(sp)
80008ddc:	439c                	lw	a5,0(a5)
80008dde:	ce3e                	sw	a5,28(sp)
    qeiv2_x->PHIDX = QEIV2_PHIDX_PHIDX_SET(phidx);
80008de0:	47b2                	lw	a5,12(sp)
80008de2:	4722                	lw	a4,8(sp)
80008de4:	c7d8                	sw	a4,12(a5)
    if (enable) {
80008de6:	00714783          	lbu	a5,7(sp)
80008dea:	c799                	beqz	a5,80008df8 <.L8>
        tmp |= QEIV2_CR_PHCALIZ_MASK;
80008dec:	4772                	lw	a4,28(sp)
80008dee:	002007b7          	lui	a5,0x200
80008df2:	8fd9                	or	a5,a5,a4
80008df4:	ce3e                	sw	a5,28(sp)
80008df6:	a039                	j	80008e04 <.L9>

80008df8 <.L8>:
        tmp &= ~QEIV2_CR_PHCALIZ_MASK;
80008df8:	4772                	lw	a4,28(sp)
80008dfa:	ffe007b7          	lui	a5,0xffe00
80008dfe:	17fd                	addi	a5,a5,-1 # ffdfffff <__AHB_SRAM_segment_end__+0xfbf7fff>
80008e00:	8ff9                	and	a5,a5,a4
80008e02:	ce3e                	sw	a5,28(sp)

80008e04 <.L9>:
    if (ignore_ab) {
80008e04:	00614783          	lbu	a5,6(sp)
80008e08:	c799                	beqz	a5,80008e16 <.L10>
        tmp |= QEIV2_CR_Z_ONLY_EN_MASK;
80008e0a:	4772                	lw	a4,28(sp)
80008e0c:	001007b7          	lui	a5,0x100
80008e10:	8fd9                	or	a5,a5,a4
80008e12:	ce3e                	sw	a5,28(sp)
80008e14:	a039                	j	80008e22 <.L11>

80008e16 <.L10>:
        tmp &= ~QEIV2_CR_Z_ONLY_EN_MASK;
80008e16:	4772                	lw	a4,28(sp)
80008e18:	fff007b7          	lui	a5,0xfff00
80008e1c:	17fd                	addi	a5,a5,-1 # ffefffff <__AHB_SRAM_segment_end__+0xfcf7fff>
80008e1e:	8ff9                	and	a5,a5,a4
80008e20:	ce3e                	sw	a5,28(sp)

80008e22 <.L11>:
    qeiv2_x->CR = tmp;
80008e22:	47b2                	lw	a5,12(sp)
80008e24:	4772                	lw	a4,28(sp)
80008e26:	c398                	sw	a4,0(a5)
}
80008e28:	0001                	nop
80008e2a:	6105                	addi	sp,sp,32
80008e2c:	8082                	ret

Disassembly of section .text.qeiv2_set_work_mode:

80008e2e <qeiv2_set_work_mode>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] mode @ref qeiv2_work_mode_t
 */
static inline void qeiv2_set_work_mode(QEIV2_Type *qeiv2_x, qeiv2_work_mode_t mode)
{
80008e2e:	1141                	addi	sp,sp,-16
80008e30:	c62a                	sw	a0,12(sp)
80008e32:	87ae                	mv	a5,a1
80008e34:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ENCTYP_MASK) | QEIV2_CR_ENCTYP_SET(mode);
80008e38:	47b2                	lw	a5,12(sp)
80008e3a:	439c                	lw	a5,0(a5)
80008e3c:	ff87f713          	andi	a4,a5,-8
80008e40:	00b14783          	lbu	a5,11(sp)
80008e44:	8b9d                	andi	a5,a5,7
80008e46:	8f5d                	or	a4,a4,a5
80008e48:	47b2                	lw	a5,12(sp)
80008e4a:	c398                	sw	a4,0(a5)
}
80008e4c:	0001                	nop
80008e4e:	0141                	addi	sp,sp,16
80008e50:	8082                	ret

Disassembly of section .text.qeiv2_config_abz_uvw_signal_edge:

80008e52 <qeiv2_config_abz_uvw_signal_edge>:
 * @param[in] sigz_en enable signal Z/W
 * @param[in] posedge_en enable rise edge
 * @param[in] negedge_en enable fall edge
 */
static inline void qeiv2_config_abz_uvw_signal_edge(QEIV2_Type *qeiv2_x, bool siga_en, bool sigb_en, bool sigz_en, bool posedge_en, bool negedge_en)
{
80008e52:	1141                	addi	sp,sp,-16
80008e54:	c62a                	sw	a0,12(sp)
80008e56:	852e                	mv	a0,a1
80008e58:	85b2                	mv	a1,a2
80008e5a:	8636                	mv	a2,a3
80008e5c:	86ba                	mv	a3,a4
80008e5e:	873e                	mv	a4,a5
80008e60:	87aa                	mv	a5,a0
80008e62:	00f105a3          	sb	a5,11(sp)
80008e66:	87ae                	mv	a5,a1
80008e68:	00f10523          	sb	a5,10(sp)
80008e6c:	87b2                	mv	a5,a2
80008e6e:	00f104a3          	sb	a5,9(sp)
80008e72:	87b6                	mv	a5,a3
80008e74:	00f10423          	sb	a5,8(sp)
80008e78:	87ba                	mv	a5,a4
80008e7a:	00f103a3          	sb	a5,7(sp)
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80008e7e:	47b2                	lw	a5,12(sp)
80008e80:	1007a783          	lw	a5,256(a5)
80008e84:	fe07f713          	andi	a4,a5,-32
                                           | QEIV2_QEI_CFG_POSIDGE_EN_MASK | QEIV2_QEI_CFG_NEGEDGE_EN_MASK))
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80008e88:	00b14683          	lbu	a3,11(sp)
80008e8c:	00a14783          	lbu	a5,10(sp)
80008e90:	0786                	slli	a5,a5,0x1
80008e92:	8b89                	andi	a5,a5,2
80008e94:	8edd                	or	a3,a3,a5
80008e96:	00914783          	lbu	a5,9(sp)
80008e9a:	078a                	slli	a5,a5,0x2
80008e9c:	8b91                	andi	a5,a5,4
80008e9e:	8edd                	or	a3,a3,a5
                     | QEIV2_QEI_CFG_POSIDGE_EN_SET(posedge_en) | QEIV2_QEI_CFG_NEGEDGE_EN_SET(negedge_en));
80008ea0:	00814783          	lbu	a5,8(sp)
80008ea4:	078e                	slli	a5,a5,0x3
80008ea6:	8ba1                	andi	a5,a5,8
80008ea8:	8edd                	or	a3,a3,a5
80008eaa:	00714783          	lbu	a5,7(sp)
80008eae:	0792                	slli	a5,a5,0x4
80008eb0:	8bc1                	andi	a5,a5,16
80008eb2:	8fd5                	or	a5,a5,a3
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80008eb4:	8f5d                	or	a4,a4,a5
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80008eb6:	47b2                	lw	a5,12(sp)
80008eb8:	10e7a023          	sw	a4,256(a5)
}
80008ebc:	0001                	nop
80008ebe:	0141                	addi	sp,sp,16
80008ec0:	8082                	ret

Disassembly of section .text.console_init:

80008ec2 <console_init>:
#include "hpm_uart_drv.h"

static UART_Type* g_console_uart = NULL;

hpm_stat_t console_init(console_config_t *cfg)
{
80008ec2:	7139                	addi	sp,sp,-64
80008ec4:	de06                	sw	ra,60(sp)
80008ec6:	c62a                	sw	a0,12(sp)
    hpm_stat_t stat = status_fail;
80008ec8:	4785                	li	a5,1
80008eca:	d63e                	sw	a5,44(sp)

    /* disable buffer in standard library */
    setvbuf(stdin, NULL, _IONBF, 0);
80008ecc:	012007b7          	lui	a5,0x1200
80008ed0:	04c7a783          	lw	a5,76(a5) # 120004c <stdin>
80008ed4:	4681                	li	a3,0
80008ed6:	4609                	li	a2,2
80008ed8:	4581                	li	a1,0
80008eda:	853e                	mv	a0,a5
80008edc:	2c41                	jal	8000916c <setvbuf>
    setvbuf(stdout, NULL, _IONBF, 0);
80008ede:	012007b7          	lui	a5,0x1200
80008ee2:	0487a783          	lw	a5,72(a5) # 1200048 <stdout>
80008ee6:	4681                	li	a3,0
80008ee8:	4609                	li	a2,2
80008eea:	4581                	li	a1,0
80008eec:	853e                	mv	a0,a5
80008eee:	2cbd                	jal	8000916c <setvbuf>

    if (cfg->type == CONSOLE_TYPE_UART) {
80008ef0:	47b2                	lw	a5,12(sp)
80008ef2:	439c                	lw	a5,0(a5)
80008ef4:	eba1                	bnez	a5,80008f44 <.L2>

80008ef6 <.LBB2>:
        uart_config_t config = {0};
80008ef6:	c802                	sw	zero,16(sp)
80008ef8:	ca02                	sw	zero,20(sp)
80008efa:	cc02                	sw	zero,24(sp)
80008efc:	ce02                	sw	zero,28(sp)
80008efe:	d002                	sw	zero,32(sp)
80008f00:	d202                	sw	zero,36(sp)
80008f02:	d402                	sw	zero,40(sp)
        uart_default_config((UART_Type *)cfg->base, &config);
80008f04:	47b2                	lw	a5,12(sp)
80008f06:	43dc                	lw	a5,4(a5)
80008f08:	873e                	mv	a4,a5
80008f0a:	081c                	addi	a5,sp,16
80008f0c:	85be                	mv	a1,a5
80008f0e:	853a                	mv	a0,a4
80008f10:	d53fe0ef          	jal	80007c62 <uart_default_config>
        config.src_freq_in_hz = cfg->src_freq_in_hz;
80008f14:	47b2                	lw	a5,12(sp)
80008f16:	479c                	lw	a5,8(a5)
80008f18:	c83e                	sw	a5,16(sp)
        config.baudrate = cfg->baudrate;
80008f1a:	47b2                	lw	a5,12(sp)
80008f1c:	47dc                	lw	a5,12(a5)
80008f1e:	ca3e                	sw	a5,20(sp)
        stat = uart_init((UART_Type *)cfg->base, &config);
80008f20:	47b2                	lw	a5,12(sp)
80008f22:	43dc                	lw	a5,4(a5)
80008f24:	873e                	mv	a4,a5
80008f26:	081c                	addi	a5,sp,16
80008f28:	85be                	mv	a1,a5
80008f2a:	853a                	mv	a0,a4
80008f2c:	9affb0ef          	jal	800048da <uart_init>
80008f30:	d62a                	sw	a0,44(sp)
        if (status_success == stat) {
80008f32:	57b2                	lw	a5,44(sp)
80008f34:	eb81                	bnez	a5,80008f44 <.L2>
            g_console_uart = (UART_Type *)cfg->base;
80008f36:	47b2                	lw	a5,12(sp)
80008f38:	43dc                	lw	a5,4(a5)
80008f3a:	873e                	mv	a4,a5
80008f3c:	012007b7          	lui	a5,0x1200
80008f40:	02e7a223          	sw	a4,36(a5) # 1200024 <g_console_uart>

80008f44 <.L2>:
        }
    }

    return stat;
80008f44:	57b2                	lw	a5,44(sp)
}
80008f46:	853e                	mv	a0,a5
80008f48:	50f2                	lw	ra,60(sp)
80008f4a:	6121                	addi	sp,sp,64
80008f4c:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_write:

80008f4e <__SEGGER_RTL_X_file_write>:
__attribute__((used)) FILE *stdin  = &__SEGGER_RTL_stdin_file;  /* NOTE: Provide implementation of stdin for RTL. */
__attribute__((used)) FILE *stdout = &__SEGGER_RTL_stdout_file; /* NOTE: Provide implementation of stdout for RTL. */
__attribute__((used)) FILE *stderr = &__SEGGER_RTL_stderr_file; /* NOTE: Provide implementation of stderr for RTL. */

__attribute__((used)) int __SEGGER_RTL_X_file_write(__SEGGER_RTL_FILE *file, const char *data, unsigned int size)
{
80008f4e:	7179                	addi	sp,sp,-48
80008f50:	d606                	sw	ra,44(sp)
80008f52:	c62a                	sw	a0,12(sp)
80008f54:	c42e                	sw	a1,8(sp)
80008f56:	c232                	sw	a2,4(sp)
    unsigned int count;
    (void)file;
    for (count = 0; count < size; count++) {
80008f58:	ce02                	sw	zero,28(sp)
80008f5a:	a0b9                	j	80008fa8 <.L13>

80008f5c <.L17>:
        if (data[count] == '\n') {
80008f5c:	4722                	lw	a4,8(sp)
80008f5e:	47f2                	lw	a5,28(sp)
80008f60:	97ba                	add	a5,a5,a4
80008f62:	0007c703          	lbu	a4,0(a5)
80008f66:	47a9                	li	a5,10
80008f68:	00f71d63          	bne	a4,a5,80008f82 <.L20>
            while (status_success != uart_send_byte(g_console_uart, '\r')) {
80008f6c:	0001                	nop

80008f6e <.L15>:
80008f6e:	012007b7          	lui	a5,0x1200
80008f72:	0247a783          	lw	a5,36(a5) # 1200024 <g_console_uart>
80008f76:	45b5                	li	a1,13
80008f78:	853e                	mv	a0,a5
80008f7a:	b2dfb0ef          	jal	80004aa6 <uart_send_byte>
80008f7e:	87aa                	mv	a5,a0
80008f80:	f7fd                	bnez	a5,80008f6e <.L15>

80008f82 <.L20>:
            }
        }
        while (status_success != uart_send_byte(g_console_uart, data[count])) {
80008f82:	0001                	nop

80008f84 <.L16>:
80008f84:	012007b7          	lui	a5,0x1200
80008f88:	0247a683          	lw	a3,36(a5) # 1200024 <g_console_uart>
80008f8c:	4722                	lw	a4,8(sp)
80008f8e:	47f2                	lw	a5,28(sp)
80008f90:	97ba                	add	a5,a5,a4
80008f92:	0007c783          	lbu	a5,0(a5)
80008f96:	85be                	mv	a1,a5
80008f98:	8536                	mv	a0,a3
80008f9a:	b0dfb0ef          	jal	80004aa6 <uart_send_byte>
80008f9e:	87aa                	mv	a5,a0
80008fa0:	f3f5                	bnez	a5,80008f84 <.L16>
    for (count = 0; count < size; count++) {
80008fa2:	47f2                	lw	a5,28(sp)
80008fa4:	0785                	addi	a5,a5,1
80008fa6:	ce3e                	sw	a5,28(sp)

80008fa8 <.L13>:
80008fa8:	4772                	lw	a4,28(sp)
80008faa:	4792                	lw	a5,4(sp)
80008fac:	faf768e3          	bltu	a4,a5,80008f5c <.L17>
        }
    }
    while (status_success != uart_flush(g_console_uart)) {
80008fb0:	0001                	nop

80008fb2 <.L18>:
80008fb2:	012007b7          	lui	a5,0x1200
80008fb6:	0247a783          	lw	a5,36(a5) # 1200024 <g_console_uart>
80008fba:	853e                	mv	a0,a5
80008fbc:	f9ffe0ef          	jal	80007f5a <uart_flush>
80008fc0:	87aa                	mv	a5,a0
80008fc2:	fbe5                	bnez	a5,80008fb2 <.L18>
    }
    return count;
80008fc4:	47f2                	lw	a5,28(sp)

}
80008fc6:	853e                	mv	a0,a5
80008fc8:	50b2                	lw	ra,44(sp)
80008fca:	6145                	addi	sp,sp,48
80008fcc:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_stat:

80008fce <__SEGGER_RTL_X_file_stat>:
    }
    return 1;
}

__attribute__((used)) int __SEGGER_RTL_X_file_stat(__SEGGER_RTL_FILE *stream)
{
80008fce:	1141                	addi	sp,sp,-16
80008fd0:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 0;
80008fd2:	4781                	li	a5,0
}
80008fd4:	853e                	mv	a0,a5
80008fd6:	0141                	addi	sp,sp,16
80008fd8:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_bufsize:

80008fda <__SEGGER_RTL_X_file_bufsize>:

__attribute__((used)) int __SEGGER_RTL_X_file_bufsize(__SEGGER_RTL_FILE *stream)
{
80008fda:	1141                	addi	sp,sp,-16
80008fdc:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 1;
80008fde:	4785                	li	a5,1
}
80008fe0:	853e                	mv	a0,a5
80008fe2:	0141                	addi	sp,sp,16
80008fe4:	8082                	ret

Disassembly of section .text.qeiv2_get_current_count:

80008fe6 <qeiv2_get_current_count>:
{
80008fe6:	1141                	addi	sp,sp,-16
80008fe8:	c62a                	sw	a0,12(sp)
80008fea:	87ae                	mv	a5,a1
80008fec:	00f105a3          	sb	a5,11(sp)
    return *(&qeiv2_x->COUNT[QEIV2_COUNT_CURRENT].Z + type);
80008ff0:	47b2                	lw	a5,12(sp)
80008ff2:	03078713          	addi	a4,a5,48
80008ff6:	00b14783          	lbu	a5,11(sp)
80008ffa:	078a                	slli	a5,a5,0x2
80008ffc:	97ba                	add	a5,a5,a4
80008ffe:	439c                	lw	a5,0(a5)
}
80009000:	853e                	mv	a0,a5
80009002:	0141                	addi	sp,sp,16
80009004:	8082                	ret

Disassembly of section .text.qeiv2_get_current_phase_phcnt:

80009006 <qeiv2_get_current_phase_phcnt>:
{
80009006:	1101                	addi	sp,sp,-32
80009008:	ce06                	sw	ra,28(sp)
8000900a:	c62a                	sw	a0,12(sp)
    return QEIV2_COUNT_PH_PHCNT_GET(qeiv2_get_current_count(qeiv2_x, qeiv2_counter_type_phase));
8000900c:	4585                	li	a1,1
8000900e:	4532                	lw	a0,12(sp)
80009010:	3fd9                	jal	80008fe6 <qeiv2_get_current_count>
80009012:	872a                	mv	a4,a0
80009014:	002007b7          	lui	a5,0x200
80009018:	17fd                	addi	a5,a5,-1 # 1fffff <__AXI_SRAM_segment_size__+0x17ffff>
8000901a:	8ff9                	and	a5,a5,a4
}
8000901c:	853e                	mv	a0,a5
8000901e:	40f2                	lw	ra,28(sp)
80009020:	6105                	addi	sp,sp,32
80009022:	8082                	ret

Disassembly of section .text.libc.__riscv_save_12:

80009024 <__riscv_save_12>:
80009024:	7139                	addi	sp,sp,-64
80009026:	4301                	li	t1,0
80009028:	c66e                	sw	s11,12(sp)
8000902a:	a019                	j	80009030 <.L__riscv_save_s10_down>

8000902c <__riscv_save_10>:
8000902c:	7139                	addi	sp,sp,-64
8000902e:	4341                	li	t1,16

80009030 <.L__riscv_save_s10_down>:
80009030:	c86a                	sw	s10,16(sp)
80009032:	ca66                	sw	s9,20(sp)
80009034:	cc62                	sw	s8,24(sp)
80009036:	ce5e                	sw	s7,28(sp)
80009038:	a021                	j	80009040 <.L__riscv_save_s6_down>

8000903a <__riscv_save_4>:
8000903a:	7139                	addi	sp,sp,-64
8000903c:	02000313          	li	t1,32

80009040 <.L__riscv_save_s6_down>:
80009040:	d05a                	sw	s6,32(sp)
80009042:	d256                	sw	s5,36(sp)
80009044:	d452                	sw	s4,40(sp)
80009046:	d64e                	sw	s3,44(sp)
80009048:	d84a                	sw	s2,48(sp)
8000904a:	da26                	sw	s1,52(sp)
8000904c:	dc22                	sw	s0,56(sp)
8000904e:	de06                	sw	ra,60(sp)
80009050:	911a                	add	sp,sp,t1
80009052:	8282                	jr	t0

Disassembly of section .text.libc.__riscv_restore_12:

80009054 <__riscv_restore_12>:
80009054:	4db2                	lw	s11,12(sp)
80009056:	0141                	addi	sp,sp,16

80009058 <__riscv_restore_11>:
80009058:	4d02                	lw	s10,0(sp)

8000905a <__riscv_restore_10>:
8000905a:	4c92                	lw	s9,4(sp)

8000905c <__riscv_restore_9>:
8000905c:	4c22                	lw	s8,8(sp)

8000905e <__riscv_restore_8>:
8000905e:	4bb2                	lw	s7,12(sp)
80009060:	0141                	addi	sp,sp,16

80009062 <__riscv_restore_7>:
80009062:	4b02                	lw	s6,0(sp)

80009064 <__riscv_restore_6>:
80009064:	4a92                	lw	s5,4(sp)

80009066 <__riscv_restore_5>:
80009066:	4a22                	lw	s4,8(sp)

80009068 <__riscv_restore_4>:
80009068:	49b2                	lw	s3,12(sp)
8000906a:	0141                	addi	sp,sp,16

8000906c <__riscv_restore_3>:
8000906c:	4902                	lw	s2,0(sp)

8000906e <__riscv_restore_2>:
8000906e:	4492                	lw	s1,4(sp)

80009070 <__riscv_restore_1>:
80009070:	4422                	lw	s0,8(sp)

80009072 <__riscv_restore_0>:
80009072:	40b2                	lw	ra,12(sp)
80009074:	0141                	addi	sp,sp,16
80009076:	8082                	ret

Disassembly of section .text.libc.itoa:

80009078 <itoa>:
80009078:	1141                	addi	sp,sp,-16
8000907a:	c606                	sw	ra,12(sp)
8000907c:	c422                	sw	s0,8(sp)
8000907e:	842e                	mv	s0,a1
80009080:	00055963          	bgez	a0,80009092 <itoa+0x1a>
80009084:	45a9                	li	a1,10
80009086:	00b61663          	bne	a2,a1,80009092 <itoa+0x1a>
8000908a:	4629                	li	a2,10
8000908c:	4685                	li	a3,1
8000908e:	85a2                	mv	a1,s0
80009090:	a019                	j	80009096 <itoa+0x1e>
80009092:	85a2                	mv	a1,s0
80009094:	4681                	li	a3,0
80009096:	bb8fc0ef          	jal	8000544e <__SEGGER_RTL_xtoa>
8000909a:	8522                	mv	a0,s0
8000909c:	40b2                	lw	ra,12(sp)
8000909e:	4422                	lw	s0,8(sp)
800090a0:	0141                	addi	sp,sp,16
800090a2:	8082                	ret

Disassembly of section .text.libc.abort:

800090a4 <abort>:
800090a4:	1141                	addi	sp,sp,-16
800090a6:	c606                	sw	ra,12(sp)
800090a8:	4501                	li	a0,0
800090aa:	2011                	jal	800090ae <raise>
800090ac:	bff5                	j	800090a8 <abort+0x4>

Disassembly of section .text.libc.raise:

800090ae <raise>:
800090ae:	1141                	addi	sp,sp,-16
800090b0:	c606                	sw	ra,12(sp)
800090b2:	4615                	li	a2,5
800090b4:	55fd                	li	a1,-1
800090b6:	04a66163          	bltu	a2,a0,800090f8 <raise+0x4a>
800090ba:	00251693          	slli	a3,a0,0x2
800090be:	01200637          	lui	a2,0x1200
800090c2:	00060613          	mv	a2,a2
800090c6:	96b2                	add	a3,a3,a2
800090c8:	4290                	lw	a2,0(a3)
800090ca:	80005737          	lui	a4,0x80005
800090ce:	50a70713          	addi	a4,a4,1290 # 8000550a <__SEGGER_RTL_SIGNAL_SIG_IGN>
800090d2:	c298                	sw	a4,0(a3)
800090d4:	c615                	beqz	a2,80009100 <raise+0x52>
800090d6:	800057b7          	lui	a5,0x80005
800090da:	50878793          	addi	a5,a5,1288 # 80005508 <__SEGGER_RTL_SIGNAL_SIG_ERR>
800090de:	00f60d63          	beq	a2,a5,800090f8 <raise+0x4a>
800090e2:	00e60a63          	beq	a2,a4,800090f6 <raise+0x48>
800090e6:	800055b7          	lui	a1,0x80005
800090ea:	50658593          	addi	a1,a1,1286 # 80005506 <__SEGGER_RTL_SIGNAL_SIG_DFL>
800090ee:	00b60963          	beq	a2,a1,80009100 <raise+0x52>
800090f2:	c28c                	sw	a1,0(a3)
800090f4:	9602                	jalr	a2
800090f6:	4581                	li	a1,0
800090f8:	852e                	mv	a0,a1
800090fa:	40b2                	lw	ra,12(sp)
800090fc:	0141                	addi	sp,sp,16
800090fe:	8082                	ret
80009100:	4505                	li	a0,1
80009102:	f63f90ef          	jal	80003064 <exit>

Disassembly of section .text.libc.__SEGGER_RTL_puts_no_nl:

80009106 <__SEGGER_RTL_puts_no_nl>:
80009106:	1141                	addi	sp,sp,-16
80009108:	c606                	sw	ra,12(sp)
8000910a:	c422                	sw	s0,8(sp)
8000910c:	c226                	sw	s1,4(sp)
8000910e:	012005b7          	lui	a1,0x1200
80009112:	0485a403          	lw	s0,72(a1) # 1200048 <stdout>
80009116:	84aa                	mv	s1,a0
80009118:	35f000ef          	jal	80009c76 <strlen>
8000911c:	862a                	mv	a2,a0
8000911e:	8522                	mv	a0,s0
80009120:	85a6                	mv	a1,s1
80009122:	40b2                	lw	ra,12(sp)
80009124:	4422                	lw	s0,8(sp)
80009126:	4492                	lw	s1,4(sp)
80009128:	0141                	addi	sp,sp,16
8000912a:	b515                	j	80008f4e <__SEGGER_RTL_X_file_write>

Disassembly of section .text.libc.fwrite:

8000912c <fwrite>:
8000912c:	1101                	addi	sp,sp,-32
8000912e:	ce06                	sw	ra,28(sp)
80009130:	cc22                	sw	s0,24(sp)
80009132:	ca26                	sw	s1,20(sp)
80009134:	c84a                	sw	s2,16(sp)
80009136:	c64e                	sw	s3,12(sp)
80009138:	84b6                	mv	s1,a3
8000913a:	89b2                	mv	s3,a2
8000913c:	842e                	mv	s0,a1
8000913e:	892a                	mv	s2,a0
80009140:	8536                	mv	a0,a3
80009142:	3571                	jal	80008fce <__SEGGER_RTL_X_file_stat>
80009144:	00054663          	bltz	a0,80009150 <fwrite+0x24>
80009148:	02898633          	mul	a2,s3,s0
8000914c:	00867463          	bgeu	a2,s0,80009154 <fwrite+0x28>
80009150:	4501                	li	a0,0
80009152:	a031                	j	8000915e <fwrite+0x32>
80009154:	8526                	mv	a0,s1
80009156:	85ca                	mv	a1,s2
80009158:	3bdd                	jal	80008f4e <__SEGGER_RTL_X_file_write>
8000915a:	02855533          	divu	a0,a0,s0
8000915e:	40f2                	lw	ra,28(sp)
80009160:	4462                	lw	s0,24(sp)
80009162:	44d2                	lw	s1,20(sp)
80009164:	4942                	lw	s2,16(sp)
80009166:	49b2                	lw	s3,12(sp)
80009168:	6105                	addi	sp,sp,32
8000916a:	8082                	ret

Disassembly of section .text.libc.setvbuf:

8000916c <setvbuf>:
8000916c:	4501                	li	a0,0
8000916e:	8082                	ret

Disassembly of section .text.libc.__fixunssfdi:

80009170 <__fixunssfdi>:
80009170:	e0050553          	fmv.x.w	a0,fa0
80009174:	04054a63          	bltz	a0,800091c8 <.L__fixunssfdi_zero_result>
80009178:	00151613          	slli	a2,a0,0x1
8000917c:	8261                	srli	a2,a2,0x18
8000917e:	f8160613          	addi	a2,a2,-127 # 11fff81 <_flash_size+0x1fff81>
80009182:	04064363          	bltz	a2,800091c8 <.L__fixunssfdi_zero_result>
80009186:	800006b7          	lui	a3,0x80000
8000918a:	02000293          	li	t0,32
8000918e:	00565b63          	bge	a2,t0,800091a4 <.L__fixunssfdi_long_shift>
80009192:	40c00633          	neg	a2,a2
80009196:	067d                	addi	a2,a2,31
80009198:	0522                	slli	a0,a0,0x8
8000919a:	8d55                	or	a0,a0,a3
8000919c:	00c55533          	srl	a0,a0,a2
800091a0:	4581                	li	a1,0
800091a2:	8082                	ret

800091a4 <.L__fixunssfdi_long_shift>:
800091a4:	40c00633          	neg	a2,a2
800091a8:	03f60613          	addi	a2,a2,63
800091ac:	02064163          	bltz	a2,800091ce <.L__fixunssfdi_overflow_result>
800091b0:	00851593          	slli	a1,a0,0x8
800091b4:	8dd5                	or	a1,a1,a3
800091b6:	4501                	li	a0,0
800091b8:	c619                	beqz	a2,800091c6 <.L__fixunssfdi_shift_32>
800091ba:	40c006b3          	neg	a3,a2
800091be:	00d59533          	sll	a0,a1,a3
800091c2:	00c5d5b3          	srl	a1,a1,a2

800091c6 <.L__fixunssfdi_shift_32>:
800091c6:	8082                	ret

800091c8 <.L__fixunssfdi_zero_result>:
800091c8:	4501                	li	a0,0
800091ca:	4581                	li	a1,0
800091cc:	8082                	ret

800091ce <.L__fixunssfdi_overflow_result>:
800091ce:	557d                	li	a0,-1
800091d0:	55fd                	li	a1,-1
800091d2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ldouble_to_double:

800091d4 <__SEGGER_RTL_ldouble_to_double>:
800091d4:	00169793          	slli	a5,a3,0x1
800091d8:	453d                	li	a0,15
800091da:	83c5                	srli	a5,a5,0x11
800091dc:	052a                	slli	a0,a0,0xa
800091de:	80000837          	lui	a6,0x80000
800091e2:	00f56663          	bltu	a0,a5,800091ee <__SEGGER_RTL_ldouble_to_double+0x1a>
800091e6:	4501                	li	a0,0
800091e8:	0106f5b3          	and	a1,a3,a6
800091ec:	8082                	ret
800091ee:	5545                	li	a0,-15
800091f0:	6711                	lui	a4,0x4
800091f2:	052a                	slli	a0,a0,0xa
800091f4:	953e                	add	a0,a0,a5
800091f6:	3ff70713          	addi	a4,a4,1023 # 43ff <__HEAPSIZE__+0x3ff>
800091fa:	83a9                	srli	a5,a5,0xa
800091fc:	00e50963          	beq	a0,a4,8000920e <__SEGGER_RTL_ldouble_to_double+0x3a>
80009200:	0117b713          	sltiu	a4,a5,17
80009204:	40e00733          	neg	a4,a4
80009208:	8ef9                	and	a3,a3,a4
8000920a:	8e79                	and	a2,a2,a4
8000920c:	8df9                	and	a1,a1,a4
8000920e:	4741                	li	a4,16
80009210:	00f77463          	bgeu	a4,a5,80009218 <__SEGGER_RTL_ldouble_to_double+0x44>
80009214:	7ff00513          	li	a0,2047
80009218:	0106f733          	and	a4,a3,a6
8000921c:	0552                	slli	a0,a0,0x14
8000921e:	8d59                	or	a0,a0,a4
80009220:	01c65713          	srli	a4,a2,0x1c
80009224:	0692                	slli	a3,a3,0x4
80009226:	0612                	slli	a2,a2,0x4
80009228:	01c5d793          	srli	a5,a1,0x1c
8000922c:	8ed9                	or	a3,a3,a4
8000922e:	06b2                	slli	a3,a3,0xc
80009230:	00c6d593          	srli	a1,a3,0xc
80009234:	8dc9                	or	a1,a1,a0
80009236:	00f66533          	or	a0,a2,a5
8000923a:	8082                	ret

Disassembly of section .text.libc.__trunctfsf2:

8000923c <__trunctfsf2>:
8000923c:	1141                	addi	sp,sp,-16
8000923e:	c606                	sw	ra,12(sp)
80009240:	4118                	lw	a4,0(a0)
80009242:	414c                	lw	a1,4(a0)
80009244:	4510                	lw	a2,8(a0)
80009246:	4554                	lw	a3,12(a0)
80009248:	853a                	mv	a0,a4
8000924a:	3769                	jal	800091d4 <__SEGGER_RTL_ldouble_to_double>
8000924c:	bc0fc0ef          	jal	8000560c <__truncdfsf2>
80009250:	40b2                	lw	ra,12(sp)
80009252:	0141                	addi	sp,sp,16
80009254:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_signbit:

80009256 <__SEGGER_RTL_float32_signbit>:
80009256:	e0050553          	fmv.x.w	a0,fa0
8000925a:	817d                	srli	a0,a0,0x1f
8000925c:	8082                	ret

Disassembly of section .text.libc.ldexpf:

8000925e <ldexpf>:
8000925e:	e00505d3          	fmv.x.w	a1,fa0
80009262:	00159613          	slli	a2,a1,0x1
80009266:	8261                	srli	a2,a2,0x18
80009268:	f0160693          	addi	a3,a2,-255
8000926c:	f0200713          	li	a4,-254
80009270:	02e6ec63          	bltu	a3,a4,800092a8 <ldexpf+0x4a>
80009274:	9532                	add	a0,a0,a2
80009276:	fff50613          	addi	a2,a0,-1 # f03fffff <__AHB_SRAM_segment_end__+0x1f7fff>
8000927a:	0fd00693          	li	a3,253
8000927e:	00c6e963          	bltu	a3,a2,80009290 <ldexpf+0x32>
80009282:	80800637          	lui	a2,0x80800
80009286:	167d                	addi	a2,a2,-1 # 807fffff <__FLASH_segment_used_end__+0x7f5a13>
80009288:	8df1                	and	a1,a1,a2
8000928a:	055e                	slli	a0,a0,0x17
8000928c:	8d4d                	or	a0,a0,a1
8000928e:	a819                	j	800092a4 <ldexpf+0x46>
80009290:	00152513          	slti	a0,a0,1
80009294:	80000637          	lui	a2,0x80000
80009298:	8df1                	and	a1,a1,a2
8000929a:	157d                	addi	a0,a0,-1
8000929c:	7f800637          	lui	a2,0x7f800
800092a0:	8d71                	and	a0,a0,a2
800092a2:	8d4d                	or	a0,a0,a1
800092a4:	f0050553          	fmv.w.x	fa0,a0
800092a8:	8082                	ret

Disassembly of section .text.libc.floorf:

800092aa <floorf>:
800092aa:	e0050553          	fmv.x.w	a0,fa0
800092ae:	e00515d3          	fclass.s	a1,fa0
800092b2:	00151613          	slli	a2,a0,0x1
800092b6:	3bd5f693          	andi	a3,a1,957
800092ba:	01865593          	srli	a1,a2,0x18
800092be:	eea9                	bnez	a3,80009318 <floorf+0x6e>
800092c0:	07e00613          	li	a2,126
800092c4:	00b66763          	bltu	a2,a1,800092d2 <floorf+0x28>
800092c8:	04055563          	bgez	a0,80009312 <floorf+0x68>
800092cc:	bf800537          	lui	a0,0xbf800
800092d0:	a835                	j	8000930c <floorf+0x62>
800092d2:	09500613          	li	a2,149
800092d6:	02b66d63          	bltu	a2,a1,80009310 <floorf+0x66>
800092da:	f8158593          	addi	a1,a1,-127
800092de:	ff800637          	lui	a2,0xff800
800092e2:	00052693          	slti	a3,a0,0
800092e6:	40b65633          	sra	a2,a2,a1
800092ea:	8e69                	and	a2,a2,a0
800092ec:	00b51533          	sll	a0,a0,a1
800092f0:	0016c693          	xori	a3,a3,1
800092f4:	0526                	slli	a0,a0,0x9
800092f6:	8125                	srli	a0,a0,0x9
800092f8:	00153513          	seqz	a0,a0
800092fc:	8d55                	or	a0,a0,a3
800092fe:	008006b7          	lui	a3,0x800
80009302:	00b6d5b3          	srl	a1,a3,a1
80009306:	157d                	addi	a0,a0,-1 # bf7fffff <__FLASH_segment_end__+0x3e7fffff>
80009308:	8d6d                	and	a0,a0,a1
8000930a:	9532                	add	a0,a0,a2
8000930c:	f0050553          	fmv.w.x	fa0,a0
80009310:	8082                	ret
80009312:	f0000553          	fmv.w.x	fa0,zero
80009316:	8082                	ret
80009318:	f9f5                	bnez	a1,8000930c <floorf+0x62>
8000931a:	800005b7          	lui	a1,0x80000
8000931e:	8d6d                	and	a0,a0,a1
80009320:	b7f5                	j	8000930c <floorf+0x62>

Disassembly of section .text.libc.__udivdi3:

80009322 <__udivdi3>:
80009322:	872e                	mv	a4,a1
80009324:	e2b1                	bnez	a3,80009368 <__udivdi3+0x46>
80009326:	2a070863          	beqz	a4,800095d6 <__udivdi3+0x2b4>
8000932a:	01865793          	srli	a5,a2,0x18
8000932e:	8fd5                	or	a5,a5,a3
80009330:	ef85                	bnez	a5,80009368 <__udivdi3+0x46>
80009332:	00563813          	sltiu	a6,a2,5
80009336:	0016b793          	seqz	a5,a3
8000933a:	0107f7b3          	and	a5,a5,a6
8000933e:	3c078363          	beqz	a5,80009704 <__udivdi3+0x3e2>
80009342:	4689                	li	a3,2
80009344:	3ec6ce63          	blt	a3,a2,80009740 <__udivdi3+0x41e>
80009348:	4785                	li	a5,1
8000934a:	86aa                	mv	a3,a0
8000934c:	28f60f63          	beq	a2,a5,800095ea <__udivdi3+0x2c8>
80009350:	4681                	li	a3,0
80009352:	4789                	li	a5,2
80009354:	4701                	li	a4,0
80009356:	28f61a63          	bne	a2,a5,800095ea <__udivdi3+0x2c8>
8000935a:	8105                	srli	a0,a0,0x1
8000935c:	01f59693          	slli	a3,a1,0x1f
80009360:	8ec9                	or	a3,a3,a0
80009362:	0015d713          	srli	a4,a1,0x1
80009366:	a451                	j	800095ea <__udivdi3+0x2c8>
80009368:	14068e63          	beqz	a3,800094c4 <__udivdi3+0x1a2>
8000936c:	0106d813          	srli	a6,a3,0x10
80009370:	00155293          	srli	t0,a0,0x1
80009374:	01f59713          	slli	a4,a1,0x1f
80009378:	0015d893          	srli	a7,a1,0x1
8000937c:	00165313          	srli	t1,a2,0x1
80009380:	8000a3b7          	lui	t2,0x8000a
80009384:	80e38393          	addi	t2,t2,-2034 # 8000980e <__SEGGER_RTL_Moeller_inverse_lut>
80009388:	00183793          	seqz	a5,a6
8000938c:	00e2e2b3          	or	t0,t0,a4
80009390:	00479813          	slli	a6,a5,0x4
80009394:	010697b3          	sll	a5,a3,a6
80009398:	0187d713          	srli	a4,a5,0x18
8000939c:	00173713          	seqz	a4,a4
800093a0:	070e                	slli	a4,a4,0x3
800093a2:	00e79e33          	sll	t3,a5,a4
800093a6:	00e86833          	or	a6,a6,a4
800093aa:	01ce5793          	srli	a5,t3,0x1c
800093ae:	0017b793          	seqz	a5,a5
800093b2:	078a                	slli	a5,a5,0x2
800093b4:	00fe1e33          	sll	t3,t3,a5
800093b8:	00f86833          	or	a6,a6,a5
800093bc:	01ee5713          	srli	a4,t3,0x1e
800093c0:	00173713          	seqz	a4,a4
800093c4:	0706                	slli	a4,a4,0x1
800093c6:	00ee17b3          	sll	a5,t3,a4
800093ca:	00e86733          	or	a4,a6,a4
800093ce:	fff7c793          	not	a5,a5
800093d2:	83fd                	srli	a5,a5,0x1f
800093d4:	8f5d                	or	a4,a4,a5
800093d6:	00e697b3          	sll	a5,a3,a4
800093da:	01f74813          	xori	a6,a4,31
800093de:	01035733          	srl	a4,t1,a6
800093e2:	00e7efb3          	or	t6,a5,a4
800093e6:	001ff313          	andi	t1,t6,1
800093ea:	016fd713          	srli	a4,t6,0x16
800093ee:	0706                	slli	a4,a4,0x1
800093f0:	971e                	add	a4,a4,t2
800093f2:	c0075383          	lhu	t2,-1024(a4)
800093f6:	00bfd713          	srli	a4,t6,0xb
800093fa:	001fde13          	srli	t3,t6,0x1
800093fe:	00170e93          	addi	t4,a4,1
80009402:	02738733          	mul	a4,t2,t2
80009406:	03d73eb3          	mulhu	t4,a4,t4
8000940a:	8f7e                	mv	t5,t6
8000940c:	9e1a                	add	t3,t3,t1
8000940e:	40600333          	neg	t1,t1
80009412:	0392                	slli	t2,t2,0x4
80009414:	fffec713          	not	a4,t4
80009418:	93ba                	add	t2,t2,a4
8000941a:	0013d713          	srli	a4,t2,0x1
8000941e:	00e37333          	and	t1,t1,a4
80009422:	87fe                	mv	a5,t6
80009424:	03c38733          	mul	a4,t2,t3
80009428:	40e30733          	sub	a4,t1,a4
8000942c:	00f39313          	slli	t1,t2,0xf
80009430:	02e3b733          	mulhu	a4,t2,a4
80009434:	8305                	srli	a4,a4,0x1
80009436:	00e30e33          	add	t3,t1,a4
8000943a:	03fe0333          	mul	t1,t3,t6
8000943e:	03fe33b3          	mulhu	t2,t3,t6
80009442:	9f1a                	add	t5,t5,t1
80009444:	006f3733          	sltu	a4,t5,t1
80009448:	97ba                	add	a5,a5,a4
8000944a:	979e                	add	a5,a5,t2
8000944c:	40fe0733          	sub	a4,t3,a5
80009450:	03173333          	mulhu	t1,a4,a7
80009454:	03170733          	mul	a4,a4,a7
80009458:	00e283b3          	add	t2,t0,a4
8000945c:	0053b7b3          	sltu	a5,t2,t0
80009460:	989a                	add	a7,a7,t1
80009462:	00f88333          	add	t1,a7,a5
80009466:	00130893          	addi	a7,t1,1
8000946a:	03f887b3          	mul	a5,a7,t6
8000946e:	40f287b3          	sub	a5,t0,a5
80009472:	00f3b733          	sltu	a4,t2,a5
80009476:	40e00733          	neg	a4,a4
8000947a:	01f772b3          	and	t0,a4,t6
8000947e:	92be                	add	t0,t0,a5
80009480:	00f3e363          	bltu	t2,a5,80009486 <__udivdi3+0x164>
80009484:	8346                	mv	t1,a7
80009486:	01f2b733          	sltu	a4,t0,t6
8000948a:	00174713          	xori	a4,a4,1
8000948e:	971a                	add	a4,a4,t1
80009490:	01075733          	srl	a4,a4,a6
80009494:	fff70793          	addi	a5,a4,-1
80009498:	00f73733          	sltu	a4,a4,a5
8000949c:	177d                	addi	a4,a4,-1
8000949e:	8ff9                	and	a5,a5,a4
800094a0:	02f68833          	mul	a6,a3,a5
800094a4:	02f638b3          	mulhu	a7,a2,a5
800094a8:	02f60733          	mul	a4,a2,a5
800094ac:	9846                	add	a6,a6,a7
800094ae:	41058833          	sub	a6,a1,a6
800094b2:	00e535b3          	sltu	a1,a0,a4
800094b6:	40b805b3          	sub	a1,a6,a1
800094ba:	12d58163          	beq	a1,a3,800095dc <__udivdi3+0x2ba>
800094be:	00d5b533          	sltu	a0,a1,a3
800094c2:	a205                	j	800095e2 <__udivdi3+0x2c0>
800094c4:	10070963          	beqz	a4,800095d6 <__udivdi3+0x2b4>
800094c8:	12c77463          	bgeu	a4,a2,800095f0 <__udivdi3+0x2ce>
800094cc:	01065693          	srli	a3,a2,0x10
800094d0:	00155893          	srli	a7,a0,0x1
800094d4:	8000a837          	lui	a6,0x8000a
800094d8:	80e80813          	addi	a6,a6,-2034 # 8000980e <__SEGGER_RTL_Moeller_inverse_lut>
800094dc:	0016b693          	seqz	a3,a3
800094e0:	0692                	slli	a3,a3,0x4
800094e2:	00d61733          	sll	a4,a2,a3
800094e6:	01875793          	srli	a5,a4,0x18
800094ea:	0017b793          	seqz	a5,a5
800094ee:	078e                	slli	a5,a5,0x3
800094f0:	00f71733          	sll	a4,a4,a5
800094f4:	8edd                	or	a3,a3,a5
800094f6:	01c75793          	srli	a5,a4,0x1c
800094fa:	0017b793          	seqz	a5,a5
800094fe:	078a                	slli	a5,a5,0x2
80009500:	00f71733          	sll	a4,a4,a5
80009504:	8edd                	or	a3,a3,a5
80009506:	01e75793          	srli	a5,a4,0x1e
8000950a:	0017b793          	seqz	a5,a5
8000950e:	0786                	slli	a5,a5,0x1
80009510:	00f71733          	sll	a4,a4,a5
80009514:	8edd                	or	a3,a3,a5
80009516:	fff74713          	not	a4,a4
8000951a:	837d                	srli	a4,a4,0x1f
8000951c:	8ed9                	or	a3,a3,a4
8000951e:	00d59733          	sll	a4,a1,a3
80009522:	01f6c793          	xori	a5,a3,31
80009526:	00d512b3          	sll	t0,a0,a3
8000952a:	00d616b3          	sll	a3,a2,a3
8000952e:	00f8d633          	srl	a2,a7,a5
80009532:	0016f593          	andi	a1,a3,1
80009536:	00b6d793          	srli	a5,a3,0xb
8000953a:	0166d513          	srli	a0,a3,0x16
8000953e:	0506                	slli	a0,a0,0x1
80009540:	9542                	add	a0,a0,a6
80009542:	c0055503          	lhu	a0,-1024(a0)
80009546:	0016d813          	srli	a6,a3,0x1
8000954a:	00c768b3          	or	a7,a4,a2
8000954e:	0785                	addi	a5,a5,1
80009550:	02a50733          	mul	a4,a0,a0
80009554:	02f73733          	mulhu	a4,a4,a5
80009558:	87b6                	mv	a5,a3
8000955a:	982e                	add	a6,a6,a1
8000955c:	40b005b3          	neg	a1,a1
80009560:	0512                	slli	a0,a0,0x4
80009562:	fff74713          	not	a4,a4
80009566:	953a                	add	a0,a0,a4
80009568:	00155713          	srli	a4,a0,0x1
8000956c:	8df9                	and	a1,a1,a4
8000956e:	8736                	mv	a4,a3
80009570:	03050633          	mul	a2,a0,a6
80009574:	8d91                	sub	a1,a1,a2
80009576:	00f51613          	slli	a2,a0,0xf
8000957a:	02b53533          	mulhu	a0,a0,a1
8000957e:	8105                	srli	a0,a0,0x1
80009580:	9532                	add	a0,a0,a2
80009582:	02d505b3          	mul	a1,a0,a3
80009586:	02d53633          	mulhu	a2,a0,a3
8000958a:	97ae                	add	a5,a5,a1
8000958c:	00b7b5b3          	sltu	a1,a5,a1
80009590:	972e                	add	a4,a4,a1
80009592:	9732                	add	a4,a4,a2
80009594:	8d19                	sub	a0,a0,a4
80009596:	031535b3          	mulhu	a1,a0,a7
8000959a:	03150533          	mul	a0,a0,a7
8000959e:	00a28733          	add	a4,t0,a0
800095a2:	00573533          	sltu	a0,a4,t0
800095a6:	95c6                	add	a1,a1,a7
800095a8:	952e                	add	a0,a0,a1
800095aa:	00150613          	addi	a2,a0,1
800095ae:	02d605b3          	mul	a1,a2,a3
800095b2:	40b287b3          	sub	a5,t0,a1
800095b6:	00f735b3          	sltu	a1,a4,a5
800095ba:	40b005b3          	neg	a1,a1
800095be:	8df5                	and	a1,a1,a3
800095c0:	95be                	add	a1,a1,a5
800095c2:	00f76363          	bltu	a4,a5,800095c8 <__udivdi3+0x2a6>
800095c6:	8532                	mv	a0,a2
800095c8:	4701                	li	a4,0
800095ca:	00d5b5b3          	sltu	a1,a1,a3
800095ce:	0015c693          	xori	a3,a1,1
800095d2:	96aa                	add	a3,a3,a0
800095d4:	a819                	j	800095ea <__udivdi3+0x2c8>
800095d6:	02c556b3          	divu	a3,a0,a2
800095da:	a801                	j	800095ea <__udivdi3+0x2c8>
800095dc:	8d19                	sub	a0,a0,a4
800095de:	00c53533          	sltu	a0,a0,a2
800095e2:	4701                	li	a4,0
800095e4:	00154693          	xori	a3,a0,1
800095e8:	96be                	add	a3,a3,a5
800095ea:	8536                	mv	a0,a3
800095ec:	85ba                	mv	a1,a4
800095ee:	8082                	ret
800095f0:	02c758b3          	divu	a7,a4,a2
800095f4:	01065693          	srli	a3,a2,0x10
800095f8:	00155293          	srli	t0,a0,0x1
800095fc:	8000a837          	lui	a6,0x8000a
80009600:	80e80813          	addi	a6,a6,-2034 # 8000980e <__SEGGER_RTL_Moeller_inverse_lut>
80009604:	0016b693          	seqz	a3,a3
80009608:	02c885b3          	mul	a1,a7,a2
8000960c:	0692                	slli	a3,a3,0x4
8000960e:	8f0d                	sub	a4,a4,a1
80009610:	00d617b3          	sll	a5,a2,a3
80009614:	0187d593          	srli	a1,a5,0x18
80009618:	0015b593          	seqz	a1,a1
8000961c:	058e                	slli	a1,a1,0x3
8000961e:	00b797b3          	sll	a5,a5,a1
80009622:	8dd5                	or	a1,a1,a3
80009624:	01c7d693          	srli	a3,a5,0x1c
80009628:	0016b693          	seqz	a3,a3
8000962c:	068a                	slli	a3,a3,0x2
8000962e:	00d797b3          	sll	a5,a5,a3
80009632:	8dd5                	or	a1,a1,a3
80009634:	01e7d693          	srli	a3,a5,0x1e
80009638:	0016b693          	seqz	a3,a3
8000963c:	0686                	slli	a3,a3,0x1
8000963e:	00d797b3          	sll	a5,a5,a3
80009642:	8dd5                	or	a1,a1,a3
80009644:	fff7c693          	not	a3,a5
80009648:	82fd                	srli	a3,a3,0x1f
8000964a:	8dd5                	or	a1,a1,a3
8000964c:	00b71733          	sll	a4,a4,a1
80009650:	01f5c793          	xori	a5,a1,31
80009654:	00b51333          	sll	t1,a0,a1
80009658:	00b61633          	sll	a2,a2,a1
8000965c:	00f2d5b3          	srl	a1,t0,a5
80009660:	00167693          	andi	a3,a2,1
80009664:	00b65793          	srli	a5,a2,0xb
80009668:	01665513          	srli	a0,a2,0x16
8000966c:	0506                	slli	a0,a0,0x1
8000966e:	9542                	add	a0,a0,a6
80009670:	c0055503          	lhu	a0,-1024(a0)
80009674:	00165813          	srli	a6,a2,0x1
80009678:	00b762b3          	or	t0,a4,a1
8000967c:	0785                	addi	a5,a5,1
8000967e:	02a50733          	mul	a4,a0,a0
80009682:	02f73733          	mulhu	a4,a4,a5
80009686:	87b2                	mv	a5,a2
80009688:	9836                	add	a6,a6,a3
8000968a:	40d006b3          	neg	a3,a3
8000968e:	0512                	slli	a0,a0,0x4
80009690:	fff74713          	not	a4,a4
80009694:	953a                	add	a0,a0,a4
80009696:	00155713          	srli	a4,a0,0x1
8000969a:	8ef9                	and	a3,a3,a4
8000969c:	8732                	mv	a4,a2
8000969e:	030505b3          	mul	a1,a0,a6
800096a2:	8e8d                	sub	a3,a3,a1
800096a4:	00f51593          	slli	a1,a0,0xf
800096a8:	02d53533          	mulhu	a0,a0,a3
800096ac:	8105                	srli	a0,a0,0x1
800096ae:	952e                	add	a0,a0,a1
800096b0:	02c505b3          	mul	a1,a0,a2
800096b4:	02c536b3          	mulhu	a3,a0,a2
800096b8:	97ae                	add	a5,a5,a1
800096ba:	00b7b5b3          	sltu	a1,a5,a1
800096be:	972e                	add	a4,a4,a1
800096c0:	9736                	add	a4,a4,a3
800096c2:	8d19                	sub	a0,a0,a4
800096c4:	025535b3          	mulhu	a1,a0,t0
800096c8:	02550533          	mul	a0,a0,t0
800096cc:	00a307b3          	add	a5,t1,a0
800096d0:	0067b533          	sltu	a0,a5,t1
800096d4:	9596                	add	a1,a1,t0
800096d6:	952e                	add	a0,a0,a1
800096d8:	00150713          	addi	a4,a0,1
800096dc:	02c705b3          	mul	a1,a4,a2
800096e0:	40b305b3          	sub	a1,t1,a1
800096e4:	00b7b6b3          	sltu	a3,a5,a1
800096e8:	40d006b3          	neg	a3,a3
800096ec:	8ef1                	and	a3,a3,a2
800096ee:	96ae                	add	a3,a3,a1
800096f0:	00b7e363          	bltu	a5,a1,800096f6 <__udivdi3+0x3d4>
800096f4:	853a                	mv	a0,a4
800096f6:	00c6b5b3          	sltu	a1,a3,a2
800096fa:	0015c693          	xori	a3,a1,1
800096fe:	96aa                	add	a3,a3,a0
80009700:	8746                	mv	a4,a7
80009702:	b5e5                	j	800095ea <__udivdi3+0x2c8>
80009704:	01065793          	srli	a5,a2,0x10
80009708:	02c5d733          	divu	a4,a1,a2
8000970c:	8edd                	or	a3,a3,a5
8000970e:	02c707b3          	mul	a5,a4,a2
80009712:	8d9d                	sub	a1,a1,a5
80009714:	e6a9                	bnez	a3,8000975e <__udivdi3+0x43c>
80009716:	01055693          	srli	a3,a0,0x10
8000971a:	05c2                	slli	a1,a1,0x10
8000971c:	0542                	slli	a0,a0,0x10
8000971e:	8dd5                	or	a1,a1,a3
80009720:	8141                	srli	a0,a0,0x10
80009722:	02c5d5b3          	divu	a1,a1,a2
80009726:	02c587b3          	mul	a5,a1,a2
8000972a:	8e9d                	sub	a3,a3,a5
8000972c:	06c2                	slli	a3,a3,0x10
8000972e:	8d55                	or	a0,a0,a3
80009730:	02c556b3          	divu	a3,a0,a2
80009734:	05c2                	slli	a1,a1,0x10
80009736:	96ae                	add	a3,a3,a1
80009738:	00b6b533          	sltu	a0,a3,a1
8000973c:	972a                	add	a4,a4,a0
8000973e:	b575                	j	800095ea <__udivdi3+0x2c8>
80009740:	468d                	li	a3,3
80009742:	06d60d63          	beq	a2,a3,800097bc <__udivdi3+0x49a>
80009746:	4681                	li	a3,0
80009748:	4791                	li	a5,4
8000974a:	4701                	li	a4,0
8000974c:	e8f61fe3          	bne	a2,a5,800095ea <__udivdi3+0x2c8>
80009750:	8109                	srli	a0,a0,0x2
80009752:	01e59693          	slli	a3,a1,0x1e
80009756:	8ec9                	or	a3,a3,a0
80009758:	0025d713          	srli	a4,a1,0x2
8000975c:	b579                	j	800095ea <__udivdi3+0x2c8>
8000975e:	01855813          	srli	a6,a0,0x18
80009762:	05a2                	slli	a1,a1,0x8
80009764:	00851793          	slli	a5,a0,0x8
80009768:	01051693          	slli	a3,a0,0x10
8000976c:	0ff57893          	zext.b	a7,a0
80009770:	0105e5b3          	or	a1,a1,a6
80009774:	83e1                	srli	a5,a5,0x18
80009776:	0186d813          	srli	a6,a3,0x18
8000977a:	02c5d533          	divu	a0,a1,a2
8000977e:	02c506b3          	mul	a3,a0,a2
80009782:	0562                	slli	a0,a0,0x18
80009784:	8d95                	sub	a1,a1,a3
80009786:	05a2                	slli	a1,a1,0x8
80009788:	8ddd                	or	a1,a1,a5
8000978a:	02c5d6b3          	divu	a3,a1,a2
8000978e:	02c687b3          	mul	a5,a3,a2
80009792:	06c2                	slli	a3,a3,0x10
80009794:	8d9d                	sub	a1,a1,a5
80009796:	9536                	add	a0,a0,a3
80009798:	05a2                	slli	a1,a1,0x8
8000979a:	0105e5b3          	or	a1,a1,a6
8000979e:	02c5d6b3          	divu	a3,a1,a2
800097a2:	02c687b3          	mul	a5,a3,a2
800097a6:	06a2                	slli	a3,a3,0x8
800097a8:	8d9d                	sub	a1,a1,a5
800097aa:	05a2                	slli	a1,a1,0x8
800097ac:	0115e5b3          	or	a1,a1,a7
800097b0:	02c5d5b3          	divu	a1,a1,a2
800097b4:	9536                	add	a0,a0,a3
800097b6:	00b506b3          	add	a3,a0,a1
800097ba:	bd05                	j	800095ea <__udivdi3+0x2c8>
800097bc:	555555b7          	lui	a1,0x55555
800097c0:	55558593          	addi	a1,a1,1365 # 55555555 <_extram_size+0x53555555>
800097c4:	02a5b633          	mulhu	a2,a1,a0
800097c8:	02a58533          	mul	a0,a1,a0
800097cc:	02e5b6b3          	mulhu	a3,a1,a4
800097d0:	02e585b3          	mul	a1,a1,a4
800097d4:	962e                	add	a2,a2,a1
800097d6:	00b635b3          	sltu	a1,a2,a1
800097da:	9532                	add	a0,a0,a2
800097dc:	95b6                	add	a1,a1,a3
800097de:	00c536b3          	sltu	a3,a0,a2
800097e2:	96ae                	add	a3,a3,a1
800097e4:	00d60733          	add	a4,a2,a3
800097e8:	9536                	add	a0,a0,a3
800097ea:	00c73633          	sltu	a2,a4,a2
800097ee:	00d536b3          	sltu	a3,a0,a3
800097f2:	0505                	addi	a0,a0,1
800097f4:	95b2                	add	a1,a1,a2
800097f6:	00d70633          	add	a2,a4,a3
800097fa:	00153693          	seqz	a3,a0
800097fe:	00e63533          	sltu	a0,a2,a4
80009802:	96b2                	add	a3,a3,a2
80009804:	952e                	add	a0,a0,a1
80009806:	00c6b733          	sltu	a4,a3,a2
8000980a:	972a                	add	a4,a4,a0
8000980c:	bbf9                	j	800095ea <__udivdi3+0x2c8>

Disassembly of section .text.libc.memset:

80009c0e <memset>:
80009c0e:	872a                	mv	a4,a0
80009c10:	c22d                	beqz	a2,80009c72 <.Lmemset_memset_end>

80009c12 <.Lmemset_unaligned_byte_set_loop>:
80009c12:	01e51693          	slli	a3,a0,0x1e
80009c16:	c699                	beqz	a3,80009c24 <.Lmemset_fast_set>
80009c18:	00b50023          	sb	a1,0(a0)
80009c1c:	0505                	addi	a0,a0,1
80009c1e:	167d                	addi	a2,a2,-1 # ff7fffff <__AHB_SRAM_segment_end__+0xf5f7fff>
80009c20:	fa6d                	bnez	a2,80009c12 <.Lmemset_unaligned_byte_set_loop>
80009c22:	a881                	j	80009c72 <.Lmemset_memset_end>

80009c24 <.Lmemset_fast_set>:
80009c24:	0ff5f593          	zext.b	a1,a1
80009c28:	00859693          	slli	a3,a1,0x8
80009c2c:	8dd5                	or	a1,a1,a3
80009c2e:	01059693          	slli	a3,a1,0x10
80009c32:	8dd5                	or	a1,a1,a3
80009c34:	02000693          	li	a3,32
80009c38:	00d66f63          	bltu	a2,a3,80009c56 <.Lmemset_word_set>

80009c3c <.Lmemset_fast_set_loop>:
80009c3c:	c10c                	sw	a1,0(a0)
80009c3e:	c14c                	sw	a1,4(a0)
80009c40:	c50c                	sw	a1,8(a0)
80009c42:	c54c                	sw	a1,12(a0)
80009c44:	c90c                	sw	a1,16(a0)
80009c46:	c94c                	sw	a1,20(a0)
80009c48:	cd0c                	sw	a1,24(a0)
80009c4a:	cd4c                	sw	a1,28(a0)
80009c4c:	9536                	add	a0,a0,a3
80009c4e:	8e15                	sub	a2,a2,a3
80009c50:	fed676e3          	bgeu	a2,a3,80009c3c <.Lmemset_fast_set_loop>
80009c54:	ce19                	beqz	a2,80009c72 <.Lmemset_memset_end>

80009c56 <.Lmemset_word_set>:
80009c56:	4691                	li	a3,4
80009c58:	00d66863          	bltu	a2,a3,80009c68 <.Lmemset_byte_set_loop>

80009c5c <.Lmemset_word_set_loop>:
80009c5c:	c10c                	sw	a1,0(a0)
80009c5e:	9536                	add	a0,a0,a3
80009c60:	8e15                	sub	a2,a2,a3
80009c62:	fed67de3          	bgeu	a2,a3,80009c5c <.Lmemset_word_set_loop>
80009c66:	c611                	beqz	a2,80009c72 <.Lmemset_memset_end>

80009c68 <.Lmemset_byte_set_loop>:
80009c68:	00b50023          	sb	a1,0(a0)
80009c6c:	0505                	addi	a0,a0,1
80009c6e:	167d                	addi	a2,a2,-1
80009c70:	fe65                	bnez	a2,80009c68 <.Lmemset_byte_set_loop>

80009c72 <.Lmemset_memset_end>:
80009c72:	853a                	mv	a0,a4
80009c74:	8082                	ret

Disassembly of section .text.libc.strlen:

80009c76 <strlen>:
80009c76:	85aa                	mv	a1,a0
80009c78:	00357693          	andi	a3,a0,3
80009c7c:	c29d                	beqz	a3,80009ca2 <.Lstrlen_aligned>
80009c7e:	00054603          	lbu	a2,0(a0)
80009c82:	ce21                	beqz	a2,80009cda <.Lstrlen_done>
80009c84:	0505                	addi	a0,a0,1
80009c86:	00357693          	andi	a3,a0,3
80009c8a:	ce81                	beqz	a3,80009ca2 <.Lstrlen_aligned>
80009c8c:	00054603          	lbu	a2,0(a0)
80009c90:	c629                	beqz	a2,80009cda <.Lstrlen_done>
80009c92:	0505                	addi	a0,a0,1
80009c94:	00357693          	andi	a3,a0,3
80009c98:	c689                	beqz	a3,80009ca2 <.Lstrlen_aligned>
80009c9a:	00054603          	lbu	a2,0(a0)
80009c9e:	ce15                	beqz	a2,80009cda <.Lstrlen_done>
80009ca0:	0505                	addi	a0,a0,1

80009ca2 <.Lstrlen_aligned>:
80009ca2:	01010637          	lui	a2,0x1010
80009ca6:	10160613          	addi	a2,a2,257 # 1010101 <_flash_size+0x10101>
80009caa:	00761693          	slli	a3,a2,0x7

80009cae <.Lstrlen_wordstrlen>:
80009cae:	4118                	lw	a4,0(a0)
80009cb0:	0511                	addi	a0,a0,4
80009cb2:	40c707b3          	sub	a5,a4,a2
80009cb6:	fff74713          	not	a4,a4
80009cba:	8ff9                	and	a5,a5,a4
80009cbc:	8ff5                	and	a5,a5,a3
80009cbe:	dbe5                	beqz	a5,80009cae <.Lstrlen_wordstrlen>
80009cc0:	1571                	addi	a0,a0,-4
80009cc2:	01879713          	slli	a4,a5,0x18
80009cc6:	eb11                	bnez	a4,80009cda <.Lstrlen_done>
80009cc8:	0505                	addi	a0,a0,1
80009cca:	01079713          	slli	a4,a5,0x10
80009cce:	e711                	bnez	a4,80009cda <.Lstrlen_done>
80009cd0:	0505                	addi	a0,a0,1
80009cd2:	00879713          	slli	a4,a5,0x8
80009cd6:	e311                	bnez	a4,80009cda <.Lstrlen_done>
80009cd8:	0505                	addi	a0,a0,1

80009cda <.Lstrlen_done>:
80009cda:	8d0d                	sub	a0,a0,a1
80009cdc:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_current_locale:

80009cde <__SEGGER_RTL_current_locale>:
80009cde:	00000537          	lui	a0,0x0
80009ce2:	00450533          	add	a0,a0,tp
80009ce6:	00052503          	lw	a0,0(a0) # 0 <__AHB_SRAM_segment_used_size__>
80009cea:	e519                	bnez	a0,80009cf8 <__SEGGER_RTL_current_locale+0x1a>
80009cec:	00000537          	lui	a0,0x0
80009cf0:	00450533          	add	a0,a0,tp
80009cf4:	00450513          	addi	a0,a0,4 # 4 <__AHB_SRAM_segment_used_size__+0x4>
80009cf8:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_mbtowc:

80009cfa <__SEGGER_RTL_ascii_mbtowc>:
80009cfa:	4701                	li	a4,0
80009cfc:	c19d                	beqz	a1,80009d22 <__SEGGER_RTL_ascii_mbtowc+0x28>
80009cfe:	c215                	beqz	a2,80009d22 <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d00:	0005c603          	lbu	a2,0(a1)
80009d04:	01861593          	slli	a1,a2,0x18
80009d08:	0005cc63          	bltz	a1,80009d20 <__SEGGER_RTL_ascii_mbtowc+0x26>
80009d0c:	85e1                	srai	a1,a1,0x18
80009d0e:	c111                	beqz	a0,80009d12 <__SEGGER_RTL_ascii_mbtowc+0x18>
80009d10:	c110                	sw	a2,0(a0)
80009d12:	0006a023          	sw	zero,0(a3) # 800000 <__DLM_segment_end__+0x5c0000>
80009d16:	0006a223          	sw	zero,4(a3)
80009d1a:	00b03733          	snez	a4,a1
80009d1e:	a011                	j	80009d22 <__SEGGER_RTL_ascii_mbtowc+0x28>
80009d20:	5779                	li	a4,-2
80009d22:	853a                	mv	a0,a4
80009d24:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_wctomb:

80009d26 <__SEGGER_RTL_ascii_wctomb>:
80009d26:	07f00613          	li	a2,127
80009d2a:	00b67463          	bgeu	a2,a1,80009d32 <__SEGGER_RTL_ascii_wctomb+0xc>
80009d2e:	5579                	li	a0,-2
80009d30:	8082                	ret
80009d32:	00b50023          	sb	a1,0(a0)
80009d36:	4505                	li	a0,1
80009d38:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_isctype:

80009d3a <__SEGGER_RTL_ascii_isctype>:
80009d3a:	07f00613          	li	a2,127
80009d3e:	02a66263          	bltu	a2,a0,80009d62 <__SEGGER_RTL_ascii_isctype+0x28>
80009d42:	8000a637          	lui	a2,0x8000a
80009d46:	f0060613          	addi	a2,a2,-256 # 80009f00 <__SEGGER_RTL_ascii_ctype_map>
80009d4a:	9532                	add	a0,a0,a2
80009d4c:	8000a637          	lui	a2,0x8000a
80009d50:	eb660613          	addi	a2,a2,-330 # 80009eb6 <__SEGGER_RTL_ascii_ctype_mask>
80009d54:	95b2                	add	a1,a1,a2
80009d56:	00054503          	lbu	a0,0(a0)
80009d5a:	0005c583          	lbu	a1,0(a1)
80009d5e:	8d6d                	and	a0,a0,a1
80009d60:	8082                	ret
80009d62:	4501                	li	a0,0
80009d64:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_iswctype:

80009d66 <__SEGGER_RTL_ascii_iswctype>:
80009d66:	07f00613          	li	a2,127
80009d6a:	02a66263          	bltu	a2,a0,80009d8e <__SEGGER_RTL_ascii_iswctype+0x28>
80009d6e:	8000a637          	lui	a2,0x8000a
80009d72:	f0060613          	addi	a2,a2,-256 # 80009f00 <__SEGGER_RTL_ascii_ctype_map>
80009d76:	9532                	add	a0,a0,a2
80009d78:	8000a637          	lui	a2,0x8000a
80009d7c:	eb660613          	addi	a2,a2,-330 # 80009eb6 <__SEGGER_RTL_ascii_ctype_mask>
80009d80:	95b2                	add	a1,a1,a2
80009d82:	00054503          	lbu	a0,0(a0)
80009d86:	0005c583          	lbu	a1,0(a1)
80009d8a:	8d6d                	and	a0,a0,a1
80009d8c:	8082                	ret
80009d8e:	4501                	li	a0,0
80009d90:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_zero:

8000a5bc <__SEGGER_init_zero>:
8000a5bc:	4008                	lw	a0,0(s0)
8000a5be:	404c                	lw	a1,4(s0)
8000a5c0:	0421                	addi	s0,s0,8
8000a5c2:	c591                	beqz	a1,8000a5ce <.L__SEGGER_init_zero_Done>

8000a5c4 <.L__SEGGER_init_zero_Loop>:
8000a5c4:	00050023          	sb	zero,0(a0)
8000a5c8:	0505                	addi	a0,a0,1
8000a5ca:	15fd                	addi	a1,a1,-1
8000a5cc:	fde5                	bnez	a1,8000a5c4 <.L__SEGGER_init_zero_Loop>

8000a5ce <.L__SEGGER_init_zero_Done>:
8000a5ce:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_copy:

8000a5d0 <__SEGGER_init_copy>:
8000a5d0:	4008                	lw	a0,0(s0)
8000a5d2:	404c                	lw	a1,4(s0)
8000a5d4:	4410                	lw	a2,8(s0)
8000a5d6:	0431                	addi	s0,s0,12
8000a5d8:	ca09                	beqz	a2,8000a5ea <.L__SEGGER_init_copy_Done>

8000a5da <.L__SEGGER_init_copy_Loop>:
8000a5da:	00058683          	lb	a3,0(a1)
8000a5de:	00d50023          	sb	a3,0(a0)
8000a5e2:	0505                	addi	a0,a0,1
8000a5e4:	0585                	addi	a1,a1,1
8000a5e6:	167d                	addi	a2,a2,-1
8000a5e8:	fa6d                	bnez	a2,8000a5da <.L__SEGGER_init_copy_Loop>

8000a5ea <.L__SEGGER_init_copy_Done>:
8000a5ea:	8082                	ret
