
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
8000300c:	09420213          	addi	tp,tp,148 # 1200094 <__SEGGER_RTL_locale_ptr>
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
8000302a:	233010ef          	jal	80004a5c <l1c_ic_enable>
#endif
#ifdef CONFIG_NOT_ENABLE_DCACHE
        call    l1c_dc_invalidate_all
        call    l1c_dc_disable
#else
        call    l1c_dc_enable
8000302e:	1fb010ef          	jal	80004a28 <l1c_dc_enable>
        call    l1c_dc_invalidate_all
80003032:	4e7040ef          	jal	80007d18 <l1c_dc_invalidate_all>

#ifndef __NO_SYSTEM_INIT
        //
        // Call _init
        //
        call    _init
80003036:	031040ef          	jal	80007866 <_init>

8000303a <.Lpcrel_hi0>:
        // Call linker init functions which in turn performs the following:
        // * Perform segment init
        // * Perform heap init (if used)
        // * Call constructors of global Objects (if any exist)
        //
        la      s0, __SEGGER_init_table__       // Set table pointer to start of initialization table
8000303a:	8000a437          	lui	s0,0x8000a
8000303e:	6b440413          	addi	s0,s0,1716 # 8000a6b4 <__SEGGER_RTL_ascii_ctype_map+0x80>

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
8000304a:	430010ef          	jal	8000447a <_clean_up>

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
8000305e:	7f2040ef          	jal	80007850 <reset_handler>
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
8000306a:	7e6040ef          	jal	80007850 <reset_handler>
        tail    exit
8000306e:	bfdd                	j	80003064 <exit>

Disassembly of section .text.core_local_mem_to_sys_address:

80003556 <core_local_mem_to_sys_address>:
#define HPM_CORE0 (0U)
#define HPM_CORE1 (1U)

/* map core local memory(DLM/ILM) to system address */
static inline uint32_t core_local_mem_to_sys_address(uint8_t core_id, uint32_t addr)
{
80003556:	1141                	addi	sp,sp,-16
80003558:	87aa                	mv	a5,a0
8000355a:	c42e                	sw	a1,8(sp)
8000355c:	00f107a3          	sb	a5,15(sp)
    (void) core_id;
    return addr;
80003560:	47a2                	lw	a5,8(sp)
}
80003562:	853e                	mv	a0,a5
80003564:	0141                	addi	sp,sp,16
80003566:	8082                	ret

Disassembly of section .text.trgm_output_config:

80003af8 <trgm_output_config>:
 * @param[in] ptr TRGM base address
 * @param[in] output Target output
 * @param[in] config Pointer to output configuration
 */
static inline void trgm_output_config(TRGM_Type *ptr, uint8_t output, trgm_output_t *config)
{
80003af8:	1141                	addi	sp,sp,-16
80003afa:	c62a                	sw	a0,12(sp)
80003afc:	87ae                	mv	a5,a1
80003afe:	c232                	sw	a2,4(sp)
80003b00:	00f105a3          	sb	a5,11(sp)
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003b04:	4792                	lw	a5,4(sp)
80003b06:	0087c783          	lbu	a5,8(a5)
80003b0a:	86be                	mv	a3,a5
                        | (config->type & TRGM_TRGOCFG_FEDG2PEN_MASK)
80003b0c:	4792                	lw	a5,4(sp)
80003b0e:	43d8                	lw	a4,4(a5)
80003b10:	000207b7          	lui	a5,0x20
80003b14:	8ff9                	and	a5,a5,a4
80003b16:	00f6e733          	or	a4,a3,a5
                        | (config->type & TRGM_TRGOCFG_REDG2PEN_MASK)
80003b1a:	4792                	lw	a5,4(sp)
80003b1c:	43d4                	lw	a3,4(a5)
80003b1e:	67c1                	lui	a5,0x10
80003b20:	8ff5                	and	a5,a5,a3
80003b22:	00f766b3          	or	a3,a4,a5
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003b26:	4792                	lw	a5,4(sp)
80003b28:	0007c783          	lbu	a5,0(a5) # 10000 <__FLASH_segment_used_size__+0x7ff8>
80003b2c:	01279713          	slli	a4,a5,0x12
80003b30:	000407b7          	lui	a5,0x40
80003b34:	8f7d                	and	a4,a4,a5
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003b36:	00b14783          	lbu	a5,11(sp)
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003b3a:	8f55                	or	a4,a4,a3
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003b3c:	46b2                	lw	a3,12(sp)
80003b3e:	40078793          	addi	a5,a5,1024 # 40400 <__DLM_segment_size__+0x400>
80003b42:	078a                	slli	a5,a5,0x2
80003b44:	97b6                	add	a5,a5,a3
80003b46:	c398                	sw	a4,0(a5)
}
80003b48:	0001                	nop
80003b4a:	0141                	addi	sp,sp,16
80003b4c:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80003b4e <pwmv2_shadow_register_unlock>:
 * @brief unlock all shadow register
 *
 * @param[in] pwm_x PWM base address, HPM_PWMx(x=0..n)
 */
static inline void pwmv2_shadow_register_unlock(PWMV2_Type *pwm_x)
{
80003b4e:	1141                	addi	sp,sp,-16
80003b50:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80003b52:	47b2                	lw	a5,12(sp)
80003b54:	b0382737          	lui	a4,0xb0382
80003b58:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80003b5c:	c398                	sw	a4,0(a5)
}
80003b5e:	0001                	nop
80003b60:	0141                	addi	sp,sp,16
80003b62:	8082                	ret

Disassembly of section .text.pwmv2_set_trigout_cmp_index:

80003b64 <pwmv2_set_trigout_cmp_index>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param trigmux_chn @ref pwm_channel_t
 * @param cmp_index cmp index
 */
static inline void pwmv2_set_trigout_cmp_index(PWMV2_Type *pwm_x, pwm_channel_t trigmux_chn, uint8_t cmp_index)
{
80003b64:	1141                	addi	sp,sp,-16
80003b66:	c62a                	sw	a0,12(sp)
80003b68:	87ae                	mv	a5,a1
80003b6a:	8732                	mv	a4,a2
80003b6c:	00f105a3          	sb	a5,11(sp)
80003b70:	87ba                	mv	a5,a4
80003b72:	00f10523          	sb	a5,10(sp)
    pwm_x->TRIGGER_CFG[trigmux_chn] = (pwm_x->TRIGGER_CFG[trigmux_chn] & ~PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_MASK) | PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_SET(cmp_index);
80003b76:	00b14783          	lbu	a5,11(sp)
80003b7a:	4732                	lw	a4,12(sp)
80003b7c:	06078793          	addi	a5,a5,96
80003b80:	078a                	slli	a5,a5,0x2
80003b82:	97ba                	add	a5,a5,a4
80003b84:	439c                	lw	a5,0(a5)
80003b86:	fe07f693          	andi	a3,a5,-32
80003b8a:	00a14783          	lbu	a5,10(sp)
80003b8e:	01f7f713          	andi	a4,a5,31
80003b92:	00b14783          	lbu	a5,11(sp)
80003b96:	8f55                	or	a4,a4,a3
80003b98:	46b2                	lw	a3,12(sp)
80003b9a:	06078793          	addi	a5,a5,96
80003b9e:	078a                	slli	a5,a5,0x2
80003ba0:	97b6                	add	a5,a5,a3
80003ba2:	c398                	sw	a4,0(a5)
}
80003ba4:	0001                	nop
80003ba6:	0141                	addi	sp,sp,16
80003ba8:	8082                	ret

Disassembly of section .text.pwmv2_disable_software_force:

80003baa <pwmv2_disable_software_force>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param chn @ref pwm_channel_t
 */
static inline void pwmv2_disable_software_force(PWMV2_Type *pwm_x, pwm_channel_t chn)
{
80003baa:	1141                	addi	sp,sp,-16
80003bac:	c62a                	sw	a0,12(sp)
80003bae:	87ae                	mv	a5,a1
80003bb0:	00f105a3          	sb	a5,11(sp)
    pwm_x->GLB_CTRL &= ~(PWMV2_GLB_CTRL_SW_FORCE_SET((1 << chn)));
80003bb4:	47b2                	lw	a5,12(sp)
80003bb6:	1f07a703          	lw	a4,496(a5)
80003bba:	00b14783          	lbu	a5,11(sp)
80003bbe:	4685                	li	a3,1
80003bc0:	00f697b3          	sll	a5,a3,a5
80003bc4:	01079693          	slli	a3,a5,0x10
80003bc8:	00ff07b7          	lui	a5,0xff0
80003bcc:	8ff5                	and	a5,a5,a3
80003bce:	fff7c793          	not	a5,a5
80003bd2:	8f7d                	and	a4,a4,a5
80003bd4:	47b2                	lw	a5,12(sp)
80003bd6:	1ee7a823          	sw	a4,496(a5) # ff01f0 <__DLM_segment_end__+0xdb01f0>
}
80003bda:	0001                	nop
80003bdc:	0141                	addi	sp,sp,16
80003bde:	8082                	ret

Disassembly of section .text.pwmv2_counter_select_data_offset_from_shadow_value:

80003be0 <pwmv2_counter_select_data_offset_from_shadow_value>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 * @param index shadow index
 */
static inline void pwmv2_counter_select_data_offset_from_shadow_value(PWMV2_Type *pwm_x, pwm_counter_t counter, uint8_t index)
{
80003be0:	1141                	addi	sp,sp,-16
80003be2:	c62a                	sw	a0,12(sp)
80003be4:	87ae                	mv	a5,a1
80003be6:	8732                	mv	a4,a2
80003be8:	00f105a3          	sb	a5,11(sp)
80003bec:	87ba                	mv	a5,a4
80003bee:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG1 = (pwm_x->CNT[counter].CFG1 & ~PWMV2_CNT_CFG1_CNT_IN_OFF_MASK) | PWMV2_CNT_CFG1_CNT_IN_OFF_SET(index);
80003bf2:	00b14783          	lbu	a5,11(sp)
80003bf6:	4732                	lw	a4,12(sp)
80003bf8:	05078793          	addi	a5,a5,80
80003bfc:	0792                	slli	a5,a5,0x4
80003bfe:	97ba                	add	a5,a5,a4
80003c00:	43dc                	lw	a5,4(a5)
80003c02:	fe07f693          	andi	a3,a5,-32
80003c06:	00a14783          	lbu	a5,10(sp)
80003c0a:	01f7f713          	andi	a4,a5,31
80003c0e:	00b14783          	lbu	a5,11(sp)
80003c12:	8f55                	or	a4,a4,a3
80003c14:	46b2                	lw	a3,12(sp)
80003c16:	05078793          	addi	a5,a5,80
80003c1a:	0792                	slli	a5,a5,0x4
80003c1c:	97b6                	add	a5,a5,a3
80003c1e:	c3d8                	sw	a4,4(a5)
}
80003c20:	0001                	nop
80003c22:	0141                	addi	sp,sp,16
80003c24:	8082                	ret

Disassembly of section .text.pwmv2_counter_burst_disable:

80003c26 <pwmv2_counter_burst_disable>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_counter_burst_disable(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003c26:	1141                	addi	sp,sp,-16
80003c28:	c62a                	sw	a0,12(sp)
80003c2a:	87ae                	mv	a5,a1
80003c2c:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT[counter].CFG3 |= PWMV2_CNT_CFG3_CNT_BURST_MASK;
80003c30:	00b14783          	lbu	a5,11(sp)
80003c34:	4732                	lw	a4,12(sp)
80003c36:	05078793          	addi	a5,a5,80
80003c3a:	0792                	slli	a5,a5,0x4
80003c3c:	97ba                	add	a5,a5,a4
80003c3e:	47d4                	lw	a3,12(a5)
80003c40:	00b14783          	lbu	a5,11(sp)
80003c44:	6741                	lui	a4,0x10
80003c46:	177d                	addi	a4,a4,-1 # ffff <__FLASH_segment_used_size__+0x7ff7>
80003c48:	8f55                	or	a4,a4,a3
80003c4a:	46b2                	lw	a3,12(sp)
80003c4c:	05078793          	addi	a5,a5,80
80003c50:	0792                	slli	a5,a5,0x4
80003c52:	97b6                	add	a5,a5,a3
80003c54:	c7d8                	sw	a4,12(a5)
}
80003c56:	0001                	nop
80003c58:	0141                	addi	sp,sp,16
80003c5a:	8082                	ret

Disassembly of section .text.pwmv2_disable_counter:

80003c5c <pwmv2_disable_counter>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_disable_counter(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003c5c:	1141                	addi	sp,sp,-16
80003c5e:	c62a                	sw	a0,12(sp)
80003c60:	87ae                	mv	a5,a1
80003c62:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET((1 << counter));
80003c66:	47b2                	lw	a5,12(sp)
80003c68:	5407a703          	lw	a4,1344(a5)
80003c6c:	00b14783          	lbu	a5,11(sp)
80003c70:	4685                	li	a3,1
80003c72:	00f697b3          	sll	a5,a3,a5
80003c76:	8bbd                	andi	a5,a5,15
80003c78:	fff7c793          	not	a5,a5
80003c7c:	8f7d                	and	a4,a4,a5
80003c7e:	47b2                	lw	a5,12(sp)
80003c80:	54e7a023          	sw	a4,1344(a5)
}
80003c84:	0001                	nop
80003c86:	0141                	addi	sp,sp,16
80003c88:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80003c8a <pwmv2_select_cmp_source>:
 * @param cmp_index cmp index
 * @param cmp_sel @ref pwm_cmp_source_t
 * @param index source index
 */
static inline void pwmv2_select_cmp_source(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_cmp_source_t cmp_sel, uint8_t index)
{
80003c8a:	1141                	addi	sp,sp,-16
80003c8c:	c62a                	sw	a0,12(sp)
80003c8e:	87ae                	mv	a5,a1
80003c90:	8736                	mv	a4,a3
80003c92:	00f105a3          	sb	a5,11(sp)
80003c96:	87b2                	mv	a5,a2
80003c98:	00f10523          	sb	a5,10(sp)
80003c9c:	87ba                	mv	a5,a4
80003c9e:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
80003ca2:	00b14783          	lbu	a5,11(sp)
80003ca6:	4732                	lw	a4,12(sp)
80003ca8:	08078793          	addi	a5,a5,128
80003cac:	0792                	slli	a5,a5,0x4
80003cae:	97ba                	add	a5,a5,a4
80003cb0:	4398                	lw	a4,0(a5)
80003cb2:	ffc107b7          	lui	a5,0xffc10
80003cb6:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
80003cb8:	00f776b3          	and	a3,a4,a5
80003cbc:	00a14703          	lbu	a4,10(sp)
80003cc0:	00914783          	lbu	a5,9(sp)
80003cc4:	97ba                	add	a5,a5,a4
80003cc6:	01079713          	slli	a4,a5,0x10
80003cca:	003f07b7          	lui	a5,0x3f0
80003cce:	8f7d                	and	a4,a4,a5
80003cd0:	00b14783          	lbu	a5,11(sp)
80003cd4:	8f55                	or	a4,a4,a3
80003cd6:	46b2                	lw	a3,12(sp)
80003cd8:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80003cdc:	0792                	slli	a5,a5,0x4
80003cde:	97b6                	add	a5,a5,a3
80003ce0:	c398                	sw	a4,0(a5)
}
80003ce2:	0001                	nop
80003ce4:	0141                	addi	sp,sp,16
80003ce6:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80003ce8 <pwmv2_cmp_select_counter>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param cmp_index cmp index
 * @param counter_index @ref pwm_counter_t
 */
static inline void pwmv2_cmp_select_counter(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_counter_t counter_index)
{
80003ce8:	1141                	addi	sp,sp,-16
80003cea:	c62a                	sw	a0,12(sp)
80003cec:	87ae                	mv	a5,a1
80003cee:	8732                	mv	a4,a2
80003cf0:	00f105a3          	sb	a5,11(sp)
80003cf4:	87ba                	mv	a5,a4
80003cf6:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80003cfa:	00b14703          	lbu	a4,11(sp)
80003cfe:	47bd                	li	a5,15
80003d00:	02e7fc63          	bgeu	a5,a4,80003d38 <.L21>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80003d04:	00b14783          	lbu	a5,11(sp)
80003d08:	4732                	lw	a4,12(sp)
80003d0a:	08078793          	addi	a5,a5,128
80003d0e:	0792                	slli	a5,a5,0x4
80003d10:	97ba                	add	a5,a5,a4
80003d12:	4398                	lw	a4,0(a5)
80003d14:	77d1                	lui	a5,0xffff4
80003d16:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80003d18:	00f776b3          	and	a3,a4,a5
80003d1c:	00a14783          	lbu	a5,10(sp)
80003d20:	07ba                	slli	a5,a5,0xe
80003d22:	0807c733          	zext.h	a4,a5
80003d26:	00b14783          	lbu	a5,11(sp)
80003d2a:	8f55                	or	a4,a4,a3
80003d2c:	46b2                	lw	a3,12(sp)
80003d2e:	08078793          	addi	a5,a5,128
80003d32:	0792                	slli	a5,a5,0x4
80003d34:	97b6                	add	a5,a5,a3
80003d36:	c398                	sw	a4,0(a5)

80003d38 <.L21>:
    }
}
80003d38:	0001                	nop
80003d3a:	0141                	addi	sp,sp,16
80003d3c:	8082                	ret

Disassembly of section .text.adc16_init_pmt_dma:

80003d3e <adc16_init_pmt_dma>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] addr A start address of DMA write operation.
 */
static inline void adc16_init_pmt_dma(ADC16_Type *ptr, uint32_t addr)
{
80003d3e:	1141                	addi	sp,sp,-16
80003d40:	c62a                	sw	a0,12(sp)
80003d42:	c42e                	sw	a1,8(sp)
    ptr->TRG_DMA_ADDR = addr & ADC16_TRG_DMA_ADDR_TRG_DMA_ADDR_MASK;
80003d44:	47a2                	lw	a5,8(sp)
80003d46:	ffc7f713          	andi	a4,a5,-4
80003d4a:	47b2                	lw	a5,12(sp)
80003d4c:	db98                	sw	a4,48(a5)
}
80003d4e:	0001                	nop
80003d50:	0141                	addi	sp,sp,16
80003d52:	8082                	ret

Disassembly of section .text.hpm_adc_get_status_flags:

80003d54 <hpm_adc_get_status_flags>:
 * This function gets all ADC status flags.
 * @param[in] ptr An ADC peripheral base address.
 * @retval Status The ADC interrupt status flags.
 */
static inline uint32_t hpm_adc_get_status_flags(adc_type *ptr)
{
80003d54:	1101                	addi	sp,sp,-32
80003d56:	ce06                	sw	ra,28(sp)
80003d58:	c62a                	sw	a0,12(sp)
    if (ptr->module == adc_module_adc12) {
80003d5a:	47b2                	lw	a5,12(sp)
80003d5c:	0007c703          	lbu	a4,0(a5)
80003d60:	4785                	li	a5,1
80003d62:	00f71463          	bne	a4,a5,80003d6a <.L49>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_get_status_flags(ptr->adc_base.adc12);
#else
        return status_invalid_argument;
80003d66:	4789                	li	a5,2
80003d68:	a839                	j	80003d86 <.L50>

80003d6a <.L49>:
#endif
    } else if (ptr->module == adc_module_adc16) {
80003d6a:	47b2                	lw	a5,12(sp)
80003d6c:	0007c703          	lbu	a4,0(a5)
80003d70:	4789                	li	a5,2
80003d72:	00f71963          	bne	a4,a5,80003d84 <.L51>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_get_status_flags(ptr->adc_base.adc16);
80003d76:	47b2                	lw	a5,12(sp)
80003d78:	43dc                	lw	a5,4(a5)
80003d7a:	853e                	mv	a0,a5
80003d7c:	45e030ef          	jal	800071da <adc16_get_status_flags>
80003d80:	87aa                	mv	a5,a0
80003d82:	a011                	j	80003d86 <.L50>

80003d84 <.L51>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80003d84:	4789                	li	a5,2

80003d86 <.L50>:
    }
}
80003d86:	853e                	mv	a0,a5
80003d88:	40f2                	lw	ra,28(sp)
80003d8a:	6105                	addi	sp,sp,32
80003d8c:	8082                	ret

Disassembly of section .text.init_trigger_mux:

80003d8e <init_trigger_mux>:

/* =======================================================
 * 2. ADC 采样与触发矩阵初始化
 * ======================================================= */
void init_trigger_mux(TRGM_Type * ptr)
{
80003d8e:	7179                	addi	sp,sp,-48
80003d90:	d606                	sw	ra,44(sp)
80003d92:	c62a                	sw	a0,12(sp)
    trgm_output_t trgm_output_cfg;
    trgm_output_cfg.invert = false;
80003d94:	00010a23          	sb	zero,20(sp)
    trgm_output_cfg.type   = trgm_output_same_as_input;
80003d98:	cc02                	sw	zero,24(sp)
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
80003d9a:	04800793          	li	a5,72
80003d9e:	00f10e23          	sb	a5,28(sp)
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
80003da2:	085c                	addi	a5,sp,20
80003da4:	863e                	mv	a2,a5
80003da6:	03400593          	li	a1,52
80003daa:	4532                	lw	a0,12(sp)
80003dac:	33b1                	jal	80003af8 <trgm_output_config>
}
80003dae:	0001                	nop
80003db0:	50b2                	lw	ra,44(sp)
80003db2:	6145                	addi	sp,sp,48
80003db4:	8082                	ret

Disassembly of section .text.init_trigger_cfg:

80003db6 <init_trigger_cfg>:

void init_trigger_cfg(uint8_t trig_ch, bool inten)
{
80003db6:	7139                	addi	sp,sp,-64
80003db8:	de06                	sw	ra,60(sp)
80003dba:	87aa                	mv	a5,a0
80003dbc:	872e                	mv	a4,a1
80003dbe:	00f107a3          	sb	a5,15(sp)
80003dc2:	87ba                	mv	a5,a4
80003dc4:	00f10723          	sb	a5,14(sp)
    adc_pmt_config_t pmt_cfg;
    pmt_cfg.module = BOARD_BLDC_ADC_MODULE;
80003dc8:	4789                	li	a5,2
80003dca:	00f10e23          	sb	a5,28(sp)
    pmt_cfg.config.adc12.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc12.inten[0] = inten;
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
#else
    pmt_cfg.config.adc16.trig_ch   = trig_ch;
80003dce:	00f14783          	lbu	a5,15(sp)
80003dd2:	02f10623          	sb	a5,44(sp)
    pmt_cfg.config.adc16.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
80003dd6:	4785                	li	a5,1
80003dd8:	02f106a3          	sb	a5,45(sp)
    pmt_cfg.config.adc16.inten[0] = inten;
80003ddc:	00e14783          	lbu	a5,14(sp)
80003de0:	02f10223          	sb	a5,36(sp)
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
80003de4:	47a9                	li	a5,10
80003de6:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003dea:	f01047b7          	lui	a5,0xf0104
80003dee:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003df0:	087c                	addi	a5,sp,28
80003df2:	853e                	mv	a0,a5
80003df4:	516030ef          	jal	8000730a <hpm_adc_set_preempt_config>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
#else
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
80003df8:	47b9                	li	a5,14
80003dfa:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003dfe:	f01007b7          	lui	a5,0xf0100
80003e02:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003e04:	087c                	addi	a5,sp,28
80003e06:	853e                	mv	a0,a5
80003e08:	502030ef          	jal	8000730a <hpm_adc_set_preempt_config>
}
80003e0c:	0001                	nop
80003e0e:	50f2                	lw	ra,60(sp)
80003e10:	6121                	addi	sp,sp,64
80003e12:	8082                	ret

Disassembly of section .text.adc_init:

80003e14 <adc_init>:

void adc_init(void)
{
80003e14:	7139                	addi	sp,sp,-64
80003e16:	de06                	sw	ra,60(sp)
    adc_config_t cfg;
    adc_channel_config_t ch_cfg;
    cfg.module = BOARD_BLDC_ADC_MODULE;
80003e18:	4789                	li	a5,2
80003e1a:	00f10e23          	sb	a5,28(sp)
    hpm_adc_init_default_config(&cfg);
80003e1e:	087c                	addi	a5,sp,28
80003e20:	853e                	mv	a0,a5
80003e22:	408030ef          	jal	8000722a <hpm_adc_init_default_config>
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#else
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
80003e26:	4585                	li	a1,1
80003e28:	f0100537          	lui	a0,0xf0100
80003e2c:	7bf000ef          	jal	80004dea <board_init_adc_clock>
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
80003e30:	4585                	li	a1,1
80003e32:	f0104537          	lui	a0,0xf0104
80003e36:	7b5000ef          	jal	80004dea <board_init_adc_clock>
    cfg.config.adc16.res            = adc16_res_16_bits;
80003e3a:	47d5                	li	a5,21
80003e3c:	02f10223          	sb	a5,36(sp)
    cfg.config.adc16.conv_mode      = adc16_conv_mode_preemption;
80003e40:	478d                	li	a5,3
80003e42:	02f102a3          	sb	a5,37(sp)
    cfg.config.adc16.adc_clk_div    = adc16_clock_divider_4;
80003e46:	4791                	li	a5,4
80003e48:	d43e                	sw	a5,40(sp)
    cfg.config.adc16.sel_sync_ahb   = false;
80003e4a:	02010723          	sb	zero,46(sp)
    cfg.config.adc16.adc_ahb_en = true;
80003e4e:	4785                	li	a5,1
80003e50:	02f107a3          	sb	a5,47(sp)

    cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003e54:	f01007b7          	lui	a5,0xf0100
80003e58:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003e5a:	087c                	addi	a5,sp,28
80003e5c:	853e                	mv	a0,a5
80003e5e:	42c030ef          	jal	8000728a <hpm_adc_init>
    cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003e62:	f01047b7          	lui	a5,0xf0104
80003e66:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003e68:	087c                	addi	a5,sp,28
80003e6a:	853e                	mv	a0,a5
80003e6c:	41e030ef          	jal	8000728a <hpm_adc_init>
#endif

    ch_cfg.module = BOARD_BLDC_ADC_MODULE;
80003e70:	4789                	li	a5,2
80003e72:	00f10423          	sb	a5,8(sp)
    hpm_adc_init_channel_default_config(&ch_cfg);
80003e76:	003c                	addi	a5,sp,8
80003e78:	853e                	mv	a0,a5
80003e7a:	3e0030ef          	jal	8000725a <hpm_adc_init_channel_default_config>
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#else
    ch_cfg.config.adc16_ch.sample_cycle  = 20;
80003e7e:	47d1                	li	a5,20
80003e80:	cc3e                	sw	a5,24(sp)
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_U_BASE;
80003e82:	f01007b7          	lui	a5,0xf0100
80003e86:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_U;
80003e88:	47b9                	li	a5,14
80003e8a:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003e8e:	003c                	addi	a5,sp,8
80003e90:	853e                	mv	a0,a5
80003e92:	438030ef          	jal	800072ca <hpm_adc_channel_init>
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_V_BASE;
80003e96:	f01047b7          	lui	a5,0xf0104
80003e9a:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_V;
80003e9c:	47a9                	li	a5,10
80003e9e:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003ea2:	003c                	addi	a5,sp,8
80003ea4:	853e                	mv	a0,a5
80003ea6:	424030ef          	jal	800072ca <hpm_adc_channel_init>
#endif

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
80003eaa:	f047c537          	lui	a0,0xf047c
80003eae:	35c5                	jal	80003d8e <init_trigger_mux>
    init_trigger_cfg(BOARD_BLDC_ADC_TRG, true); // 依靠 DMA
80003eb0:	4585                	li	a1,1
80003eb2:	4501                	li	a0,0
80003eb4:	3709                	jal	80003db6 <init_trigger_cfg>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC16
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_TRG);
80003eb6:	4581                	li	a1,0
80003eb8:	f0100537          	lui	a0,0xf0100
80003ebc:	58e050ef          	jal	8000944a <adc16_enable_pmt_queue>
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_V_BASE, BOARD_BLDC_ADC_TRG);
80003ec0:	4581                	li	a1,0
80003ec2:	f0104537          	lui	a0,0xf0104
80003ec6:	584050ef          	jal	8000944a <adc16_enable_pmt_queue>
#endif

    hpm_adc_init_pmt_dma(&hpm_adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
80003eca:	002007b7          	lui	a5,0x200
80003ece:	00078793          	mv	a5,a5
80003ed2:	85be                	mv	a1,a5
80003ed4:	4501                	li	a0,0
80003ed6:	e80ff0ef          	jal	80003556 <core_local_mem_to_sys_address>
80003eda:	87aa                	mv	a5,a0
80003edc:	85be                	mv	a1,a5
80003ede:	012007b7          	lui	a5,0x1200
80003ee2:	08478513          	addi	a0,a5,132 # 1200084 <hpm_adc_u>
80003ee6:	464030ef          	jal	8000734a <hpm_adc_init_pmt_dma>
    hpm_adc_init_pmt_dma(&hpm_adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));
80003eea:	002007b7          	lui	a5,0x200
80003eee:	0c078793          	addi	a5,a5,192 # 2000c0 <adc_buff+0xc0>
80003ef2:	85be                	mv	a1,a5
80003ef4:	4501                	li	a0,0
80003ef6:	e60ff0ef          	jal	80003556 <core_local_mem_to_sys_address>
80003efa:	87aa                	mv	a5,a0
80003efc:	85be                	mv	a1,a5
80003efe:	012007b7          	lui	a5,0x1200
80003f02:	07c78513          	addi	a0,a5,124 # 120007c <hpm_adc_v>
80003f06:	444030ef          	jal	8000734a <hpm_adc_init_pmt_dma>

    hpm_adc_enable_interrupts(&hpm_adc_u, BOARD_BLDC_ADC_TRIG_FLAG);
80003f0a:	800005b7          	lui	a1,0x80000
80003f0e:	012007b7          	lui	a5,0x1200
80003f12:	08478513          	addi	a0,a5,132 # 1200084 <hpm_adc_u>
80003f16:	49a030ef          	jal	800073b0 <hpm_adc_enable_interrupts>
}
80003f1a:	0001                	nop
80003f1c:	50f2                	lw	ra,60(sp)
80003f1e:	6121                	addi	sp,sp,64
80003f20:	8082                	ret

Disassembly of section .text.motor_adc_midpoint:

80003f22 <motor_adc_midpoint>:

// 采集 ADC 零点偏移量 (包含 Cache 刷新优化)
void motor_adc_midpoint(void)
{
80003f22:	1101                	addi	sp,sp,-32
80003f24:	ce06                	sw	ra,28(sp)
    uint32_t adc_u_sum = 0;
80003f26:	c602                	sw	zero,12(sp)
    uint32_t adc_v_sum = 0;
80003f28:	c402                	sw	zero,8(sp)
    uint32_t times = 0;
80003f2a:	c202                	sw	zero,4(sp)

    printf("Calibrating ADC Midpoint...\n");
80003f2c:	87818513          	addi	a0,gp,-1928 # 80003110 <.LC1>
80003f30:	2e8020ef          	jal	80006218 <printf>

80003f34 <.L70>:
#endif

/* get cache control register value */
ATTR_ALWAYS_INLINE static inline uint32_t l1c_get_control(void)
{
    return read_csr(CSR_MCACHE_CTL);
80003f34:	7ca027f3          	csrr	a5,0x7ca
80003f38:	c03e                	sw	a5,0(sp)
80003f3a:	4782                	lw	a5,0(sp)

80003f3c <.LBE33>:
80003f3c:	0001                	nop

80003f3e <.LBE31>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_dc_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
80003f3e:	8b89                	andi	a5,a5,2
80003f40:	00f037b3          	snez	a5,a5
80003f44:	0ff7f793          	zext.b	a5,a5

80003f48 <.LBE29>:
    do {
        // 优化：刷新 D-Cache，确保读到的不是旧数据
        if (l1c_dc_is_enabled()) {
80003f48:	cb91                	beqz	a5,80003f5c <.L67>
            l1c_dc_invalidate((uint32_t)adc_buff, sizeof(adc_buff));
80003f4a:	002007b7          	lui	a5,0x200
80003f4e:	00078793          	mv	a5,a5
80003f52:	24000593          	li	a1,576
80003f56:	853e                	mv	a0,a5
80003f58:	333000ef          	jal	80004a8a <l1c_dc_invalidate>

80003f5c <.L67>:
        }
        
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003f5c:	002007b7          	lui	a5,0x200
80003f60:	00078793          	mv	a5,a5
80003f64:	439c                	lw	a5,0(a5)
80003f66:	0047d713          	srli	a4,a5,0x4
80003f6a:	6785                	lui	a5,0x1
80003f6c:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003f6e:	8ff9                	and	a5,a5,a4
80003f70:	4732                	lw	a4,12(sp)
80003f72:	97ba                	add	a5,a5,a4
80003f74:	c63e                	sw	a5,12(sp)
        adc_v_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[1][BOARD_BLDC_ADC_TRG*4]);
80003f76:	002007b7          	lui	a5,0x200
80003f7a:	00078793          	mv	a5,a5
80003f7e:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80003f82:	0047d713          	srli	a4,a5,0x4
80003f86:	6785                	lui	a5,0x1
80003f88:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003f8a:	8ff9                	and	a5,a5,a4
80003f8c:	4722                	lw	a4,8(sp)
80003f8e:	97ba                	add	a5,a5,a4
80003f90:	c43e                	sw	a5,8(sp)
        times++;
80003f92:	4792                	lw	a5,4(sp)
80003f94:	0785                	addi	a5,a5,1
80003f96:	c23e                	sw	a5,4(sp)
        board_delay_ms(1);
80003f98:	4505                	li	a0,1
80003f9a:	0cc040ef          	jal	80008066 <board_delay_ms>
        if (times >= CURRENT_SET_TIME_MS) {
80003f9e:	4712                	lw	a4,4(sp)
80003fa0:	0c700793          	li	a5,199
80003fa4:	00e7e363          	bltu	a5,a4,80003faa <.L72>
        if (l1c_dc_is_enabled()) {
80003fa8:	b771                	j	80003f34 <.L70>

80003faa <.L72>:
            break;
80003faa:	0001                	nop
        }
    } while (1);
    
    adc_u_midpoint = adc_u_sum / CURRENT_SET_TIME_MS;
80003fac:	4732                	lw	a4,12(sp)
80003fae:	51eb87b7          	lui	a5,0x51eb8
80003fb2:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003fb6:	02f737b3          	mulhu	a5,a4,a5
80003fba:	0067d713          	srli	a4,a5,0x6
80003fbe:	002007b7          	lui	a5,0x200
80003fc2:	24e7a023          	sw	a4,576(a5) # 200240 <adc_u_midpoint>
    adc_v_midpoint = adc_v_sum / CURRENT_SET_TIME_MS;
80003fc6:	4722                	lw	a4,8(sp)
80003fc8:	51eb87b7          	lui	a5,0x51eb8
80003fcc:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003fd0:	02f737b3          	mulhu	a5,a4,a5
80003fd4:	0067d713          	srli	a4,a5,0x6
80003fd8:	002007b7          	lui	a5,0x200
80003fdc:	24e7a223          	sw	a4,580(a5) # 200244 <adc_v_midpoint>
    printf("ADC Calibration Done: U_mid = %d, V_mid = %d\n", adc_u_midpoint, adc_v_midpoint);
80003fe0:	002007b7          	lui	a5,0x200
80003fe4:	2407a703          	lw	a4,576(a5) # 200240 <adc_u_midpoint>
80003fe8:	002007b7          	lui	a5,0x200
80003fec:	2447a783          	lw	a5,580(a5) # 200244 <adc_v_midpoint>
80003ff0:	863e                	mv	a2,a5
80003ff2:	85ba                	mv	a1,a4
80003ff4:	89818513          	addi	a0,gp,-1896 # 80003130 <.LC2>
80003ff8:	220020ef          	jal	80006218 <printf>
}
80003ffc:	0001                	nop
80003ffe:	40f2                	lw	ra,28(sp)
80004000:	6105                	addi	sp,sp,32
80004002:	8082                	ret

Disassembly of section .text.get_current_v:

80004004 <get_current_v>:
// 获取电流，读取前需要确保已在调用处执行过 Cache 刷新
int32_t get_current_u(void) {
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCU_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_u_midpoint;
}
int32_t get_current_v(void) {
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCV_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_v_midpoint;
80004004:	002007b7          	lui	a5,0x200
80004008:	00078793          	mv	a5,a5
8000400c:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80004010:	0047d713          	srli	a4,a5,0x4
80004014:	6785                	lui	a5,0x1
80004016:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80004018:	8f7d                	and	a4,a4,a5
8000401a:	002007b7          	lui	a5,0x200
8000401e:	2447a783          	lw	a5,580(a5) # 200244 <adc_v_midpoint>
80004022:	40f707b3          	sub	a5,a4,a5
}
80004026:	853e                	mv	a0,a5
80004028:	8082                	ret

Disassembly of section .text.bdc_pwm_init:

8000402a <bdc_pwm_init>:

/* =======================================================
 * 3. BDC PWM 初始化与占空比设置
 * ======================================================= */
void bdc_pwm_init(uint32_t freq_hz)
{
8000402a:	7175                	addi	sp,sp,-144
8000402c:	c706                	sw	ra,140(sp)
8000402e:	c62a                	sw	a0,12(sp)
    uint32_t bus_freq = clock_get_frequency(MOTOR_PWM_CLOCK_NAME);
80004030:	015207b7          	lui	a5,0x1520
80004034:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80004038:	1df030ef          	jal	80007a16 <clock_get_frequency>
8000403c:	deaa                	sw	a0,124(sp)
    motor_reload = bus_freq / freq_hz - 1;
8000403e:	5776                	lw	a4,124(sp)
80004040:	47b2                	lw	a5,12(sp)
80004042:	02f757b3          	divu	a5,a4,a5
80004046:	fff78713          	addi	a4,a5,-1
8000404a:	012007b7          	lui	a5,0x1200
8000404e:	04e7aa23          	sw	a4,84(a5) # 1200054 <motor_reload>

    pwmv2_deinit(MOTOR_PWM);
80004052:	f0424537          	lui	a0,0xf0424
80004056:	12d040ef          	jal	80008982 <pwmv2_deinit>

    pwmv2_cmp_config_t cmp_cfg[2] = {0};
8000405a:	ca82                	sw	zero,84(sp)
8000405c:	cc82                	sw	zero,88(sp)
8000405e:	ce82                	sw	zero,92(sp)
80004060:	d082                	sw	zero,96(sp)
80004062:	d282                	sw	zero,100(sp)
80004064:	d482                	sw	zero,104(sp)
80004066:	d682                	sw	zero,108(sp)
80004068:	d882                	sw	zero,112(sp)
    pwmv2_pair_config_t pwm_cfg = {0};
8000406a:	ce02                	sw	zero,28(sp)
8000406c:	d002                	sw	zero,32(sp)
8000406e:	d202                	sw	zero,36(sp)
80004070:	d402                	sw	zero,40(sp)
80004072:	d602                	sw	zero,44(sp)
80004074:	d802                	sw	zero,48(sp)
80004076:	da02                	sw	zero,52(sp)
80004078:	dc02                	sw	zero,56(sp)
8000407a:	de02                	sw	zero,60(sp)
8000407c:	c082                	sw	zero,64(sp)
8000407e:	c282                	sw	zero,68(sp)
80004080:	c482                	sw	zero,72(sp)
80004082:	c682                	sw	zero,76(sp)
80004084:	c882                	sw	zero,80(sp)

    cmp_cfg[0].cmp = motor_reload; 
80004086:	012007b7          	lui	a5,0x1200
8000408a:	0547a783          	lw	a5,84(a5) # 1200054 <motor_reload>
8000408e:	cabe                	sw	a5,84(sp)
    cmp_cfg[0].enable_half_cmp = false;
80004090:	04010c23          	sb	zero,88(sp)
    cmp_cfg[0].enable_hrcmp = false;
80004094:	04010ca3          	sb	zero,89(sp)
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
80004098:	04010d23          	sb	zero,90(sp)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
8000409c:	4785                	li	a5,1
8000409e:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
800040a2:	4789                	li	a5,2
800040a4:	04f10f23          	sb	a5,94(sp)
    
    cmp_cfg[1].cmp = motor_reload;
800040a8:	012007b7          	lui	a5,0x1200
800040ac:	0547a783          	lw	a5,84(a5) # 1200054 <motor_reload>
800040b0:	d2be                	sw	a5,100(sp)
    cmp_cfg[1].enable_half_cmp = false;
800040b2:	06010423          	sb	zero,104(sp)
    cmp_cfg[1].enable_hrcmp = false;
800040b6:	060104a3          	sb	zero,105(sp)
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
800040ba:	06010523          	sb	zero,106(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
800040be:	4789                	li	a5,2
800040c0:	06f10623          	sb	a5,108(sp)
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;
800040c4:	4789                	li	a5,2
800040c6:	06f10723          	sb	a5,110(sp)

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
800040ca:	087c                	addi	a5,sp,28
800040cc:	853e                	mv	a0,a5
800040ce:	78d020ef          	jal	8000705a <pwmv2_get_default_config>
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
800040d2:	087c                	addi	a5,sp,28
800040d4:	07f1                	addi	a5,a5,28
800040d6:	853e                	mv	a0,a5
800040d8:	783020ef          	jal	8000705a <pwmv2_get_default_config>
    
    pwm_cfg.pwm[0].enable_output = true;
800040dc:	4785                	li	a5,1
800040de:	00f10e23          	sb	a5,28(sp)
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
800040e2:	4789                	li	a5,2
800040e4:	02f10323          	sb	a5,38(sp)
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = 100; 
800040e8:	06400793          	li	a5,100
800040ec:	d83e                	sw	a5,48(sp)
    
    pwm_cfg.pwm[1].enable_output = true;
800040ee:	4785                	li	a5,1
800040f0:	02f10c23          	sb	a5,56(sp)
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
800040f4:	4789                	li	a5,2
800040f6:	04f10123          	sb	a5,66(sp)
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = 100; 
800040fa:	06400793          	li	a5,100
800040fe:	c6be                	sw	a5,76(sp)

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
80004100:	4581                	li	a1,0
80004102:	f0424537          	lui	a0,0xf0424
80004106:	3e99                	jal	80003c5c <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
80004108:	4581                	li	a1,0
8000410a:	f0424537          	lui	a0,0xf0424
8000410e:	098030ef          	jal	800071a6 <pwmv2_reset_counter>
    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_1); 
80004112:	4585                	li	a1,1
80004114:	f0424537          	lui	a0,0xf0424
80004118:	3691                	jal	80003c5c <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_1);  
8000411a:	4585                	li	a1,1
8000411c:	f0424537          	lui	a0,0xf0424
80004120:	086030ef          	jal	800071a6 <pwmv2_reset_counter>

    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
80004124:	08d8                	addi	a4,sp,84
80004126:	0870                	addi	a2,sp,28
80004128:	4789                	li	a5,2
8000412a:	4681                	li	a3,0
8000412c:	4581                	li	a1,0
8000412e:	f0424537          	lui	a0,0xf0424
80004132:	28f040ef          	jal	80008bc0 <pwmv2_setup_waveform_in_pair>
    
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
80004136:	478d                	li	a5,3
80004138:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
8000413c:	4791                	li	a5,4
8000413e:	06f10623          	sb	a5,108(sp)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);
80004142:	08d8                	addi	a4,sp,84
80004144:	0870                	addi	a2,sp,28
80004146:	4789                	li	a5,2
80004148:	4691                	li	a3,4
8000414a:	4589                	li	a1,2
8000414c:	f0424537          	lui	a0,0xf0424
80004150:	271040ef          	jal	80008bc0 <pwmv2_setup_waveform_in_pair>

    pwmv2_select_cmp_source(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
80004154:	46a5                	li	a3,9
80004156:	4601                	li	a2,0
80004158:	45c1                	li	a1,16
8000415a:	f0424537          	lui	a0,0xf0424
8000415e:	3635                	jal	80003c8a <pwmv2_select_cmp_source>
    pwmv2_set_trigout_cmp_index(MOTOR_PWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP);
80004160:	4641                	li	a2,16
80004162:	4581                	li	a1,0
80004164:	f0424537          	lui	a0,0xf0424
80004168:	3af5                	jal	80003b64 <pwmv2_set_trigout_cmp_index>
    pwmv2_cmp_select_counter(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);
8000416a:	4601                	li	a2,0
8000416c:	45c1                	li	a1,16
8000416e:	f0424537          	lui	a0,0xf0424
80004172:	3e9d                	jal	80003ce8 <pwmv2_cmp_select_counter>

    pwmv2_shadow_register_unlock(MOTOR_PWM);
80004174:	f0424537          	lui	a0,0xf0424
80004178:	3ad9                	jal	80003b4e <pwmv2_shadow_register_unlock>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), motor_reload, 0, false);
8000417a:	012007b7          	lui	a5,0x1200
8000417e:	0547a783          	lw	a5,84(a5) # 1200054 <motor_reload>
80004182:	4701                	li	a4,0
80004184:	4681                	li	a3,0
80004186:	863e                	mv	a2,a5
80004188:	4581                	li	a1,0
8000418a:	f0424537          	lui	a0,0xf0424
8000418e:	791020ef          	jal	8000711e <pwmv2_set_shadow_val>
    
    uint32_t turn_on_zero  = motor_reload + 1; 
80004192:	012007b7          	lui	a5,0x1200
80004196:	0547a783          	lw	a5,84(a5) # 1200054 <motor_reload>
8000419a:	0785                	addi	a5,a5,1
8000419c:	dcbe                	sw	a5,120(sp)
    uint32_t turn_off_zero = 0;
8000419e:	da82                	sw	zero,116(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false); 
800041a0:	4701                	li	a4,0
800041a2:	4681                	li	a3,0
800041a4:	5666                	lw	a2,120(sp)
800041a6:	4585                	li	a1,1
800041a8:	f0424537          	lui	a0,0xf0424
800041ac:	773020ef          	jal	8000711e <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false); 
800041b0:	4701                	li	a4,0
800041b2:	4681                	li	a3,0
800041b4:	5656                	lw	a2,116(sp)
800041b6:	4589                	li	a1,2
800041b8:	f0424537          	lui	a0,0xf0424
800041bc:	763020ef          	jal	8000711e <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false); 
800041c0:	4701                	li	a4,0
800041c2:	4681                	li	a3,0
800041c4:	5666                	lw	a2,120(sp)
800041c6:	458d                	li	a1,3
800041c8:	f0424537          	lui	a0,0xf0424
800041cc:	753020ef          	jal	8000711e <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false); 
800041d0:	4701                	li	a4,0
800041d2:	4681                	li	a3,0
800041d4:	5656                	lw	a2,116(sp)
800041d6:	4591                	li	a1,4
800041d8:	f0424537          	lui	a0,0xf0424
800041dc:	743020ef          	jal	8000711e <pwmv2_set_shadow_val>
    
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
800041e0:	4701                	li	a4,0
800041e2:	4681                	li	a3,0
800041e4:	4605                	li	a2,1
800041e6:	45a5                	li	a1,9
800041e8:	f0424537          	lui	a0,0xf0424
800041ec:	733020ef          	jal	8000711e <pwmv2_set_shadow_val>
    pwmv2_shadow_register_lock(MOTOR_PWM);
800041f0:	f0424537          	lui	a0,0xf0424
800041f4:	6a7020ef          	jal	8000709a <pwmv2_shadow_register_lock>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
800041f8:	4601                	li	a2,0
800041fa:	4581                	li	a1,0
800041fc:	f0424537          	lui	a0,0xf0424
80004200:	32c5                	jal	80003be0 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_0);
80004202:	4581                	li	a1,0
80004204:	f0424537          	lui	a0,0xf0424
80004208:	3c39                	jal	80003c26 <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_0, pwm_reload_update_on_reload);
8000420a:	4609                	li	a2,2
8000420c:	4581                	li	a1,0
8000420e:	f0424537          	lui	a0,0xf0424
80004212:	74d020ef          	jal	8000715e <pwmv2_set_reload_update_time>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
80004216:	4601                	li	a2,0
80004218:	4585                	li	a1,1
8000421a:	f0424537          	lui	a0,0xf0424
8000421e:	32c9                	jal	80003be0 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_1);
80004220:	4585                	li	a1,1
80004222:	f0424537          	lui	a0,0xf0424
80004226:	3401                	jal	80003c26 <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_1, pwm_reload_update_on_reload);
80004228:	4609                	li	a2,2
8000422a:	4585                	li	a1,1
8000422c:	f0424537          	lui	a0,0xf0424
80004230:	72f020ef          	jal	8000715e <pwmv2_set_reload_update_time>

    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
80004234:	f0424537          	lui	a0,0xf0424
80004238:	64b020ef          	jal	80007082 <pwmv2_issue_shadow_register_lock_event>
    
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
8000423c:	4581                	li	a1,0
8000423e:	f0424537          	lui	a0,0xf0424
80004242:	32a5                	jal	80003baa <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
80004244:	4585                	li	a1,1
80004246:	f0424537          	lui	a0,0xf0424
8000424a:	3285                	jal	80003baa <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
8000424c:	4589                	li	a1,2
8000424e:	f0424537          	lui	a0,0xf0424
80004252:	3aa1                	jal	80003baa <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
80004254:	458d                	li	a1,3
80004256:	f0424537          	lui	a0,0xf0424
8000425a:	3a81                	jal	80003baa <pwmv2_disable_software_force>

    pwmv2_enable_multi_counter_sync(MOTOR_PWM, 0x03);
8000425c:	458d                	li	a1,3
8000425e:	f0424537          	lui	a0,0xf0424
80004262:	651020ef          	jal	800070b2 <pwmv2_enable_multi_counter_sync>
    pwmv2_start_pwm_output_sync(MOTOR_PWM, 0x03);
80004266:	458d                	li	a1,3
80004268:	f0424537          	lui	a0,0xf0424
8000426c:	687020ef          	jal	800070f2 <pwmv2_start_pwm_output_sync>
}
80004270:	0001                	nop
80004272:	40ba                	lw	ra,140(sp)
80004274:	6149                	addi	sp,sp,144
80004276:	8082                	ret

Disassembly of section .text.bdc_set_duty:

80004278 <bdc_set_duty>:

void bdc_set_duty(float duty_percent)
{
80004278:	7139                	addi	sp,sp,-64
8000427a:	de06                	sw	ra,60(sp)
8000427c:	e62a                	fsw	fa0,12(sp)
    uint32_t duty_u, duty_v, turn_on, turn_off;

    if (duty_percent > 90.0f) duty_percent = 90.0f;
8000427e:	6732                	flw	fa4,12(sp)
80004280:	90c1a787          	flw	fa5,-1780(gp) # 800031a4 <.LC3>
80004284:	a0e797d3          	flt.s	a5,fa5,fa4
80004288:	e391                	bnez	a5,8000428c <.L83>
8000428a:	a021                	j	80004292 <.L79>

8000428c <.L83>:
8000428c:	90c1a787          	flw	fa5,-1780(gp) # 800031a4 <.LC3>
80004290:	e63e                	fsw	fa5,12(sp)

80004292 <.L79>:
    if (duty_percent < -90.0f) duty_percent = -90.0f;
80004292:	6732                	flw	fa4,12(sp)
80004294:	9101a787          	flw	fa5,-1776(gp) # 800031a8 <.LC4>
80004298:	a0f717d3          	flt.s	a5,fa4,fa5
8000429c:	e391                	bnez	a5,800042a0 <.L84>
8000429e:	a021                	j	800042a6 <.L81>

800042a0 <.L84>:
800042a0:	9101a787          	flw	fa5,-1776(gp) # 800031a8 <.LC4>
800042a4:	e63e                	fsw	fa5,12(sp)

800042a6 <.L81>:

    float u_percent = 50.0f + (duty_percent / 2.0f);
800042a6:	6732                	flw	fa4,12(sp)
800042a8:	9141a787          	flw	fa5,-1772(gp) # 800031ac <.LC5>
800042ac:	18f77753          	fdiv.s	fa4,fa4,fa5
800042b0:	9181a787          	flw	fa5,-1768(gp) # 800031b0 <.LC6>
800042b4:	00f777d3          	fadd.s	fa5,fa4,fa5
800042b8:	f63e                	fsw	fa5,44(sp)
    float v_percent = 50.0f - (duty_percent / 2.0f);
800042ba:	6732                	flw	fa4,12(sp)
800042bc:	9141a787          	flw	fa5,-1772(gp) # 800031ac <.LC5>
800042c0:	18f777d3          	fdiv.s	fa5,fa4,fa5
800042c4:	9181a707          	flw	fa4,-1768(gp) # 800031b0 <.LC6>
800042c8:	08f777d3          	fsub.s	fa5,fa4,fa5
800042cc:	f43e                	fsw	fa5,40(sp)

    pwmv2_shadow_register_unlock(MOTOR_PWM);
800042ce:	f0424537          	lui	a0,0xf0424
800042d2:	38b5                	jal	80003b4e <pwmv2_shadow_register_unlock>

    duty_u = (uint32_t)((motor_reload * u_percent) / 100.0f);
800042d4:	012007b7          	lui	a5,0x1200
800042d8:	0547a783          	lw	a5,84(a5) # 1200054 <motor_reload>
800042dc:	d017f753          	fcvt.s.wu	fa4,a5
800042e0:	77b2                	flw	fa5,44(sp)
800042e2:	10f77753          	fmul.s	fa4,fa4,fa5
800042e6:	91c1a787          	flw	fa5,-1764(gp) # 800031b4 <.LC7>
800042ea:	18f777d3          	fdiv.s	fa5,fa4,fa5
800042ee:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
800042f2:	d23e                	sw	a5,36(sp)
    turn_on  = (motor_reload - duty_u) / 2;
800042f4:	012007b7          	lui	a5,0x1200
800042f8:	0547a703          	lw	a4,84(a5) # 1200054 <motor_reload>
800042fc:	5792                	lw	a5,36(sp)
800042fe:	40f707b3          	sub	a5,a4,a5
80004302:	8385                	srli	a5,a5,0x1
80004304:	d03e                	sw	a5,32(sp)
    turn_off = (motor_reload + duty_u) / 2;
80004306:	012007b7          	lui	a5,0x1200
8000430a:	0547a703          	lw	a4,84(a5) # 1200054 <motor_reload>
8000430e:	5792                	lw	a5,36(sp)
80004310:	97ba                	add	a5,a5,a4
80004312:	8385                	srli	a5,a5,0x1
80004314:	ce3e                	sw	a5,28(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on, 0, false);
80004316:	4701                	li	a4,0
80004318:	4681                	li	a3,0
8000431a:	5602                	lw	a2,32(sp)
8000431c:	4585                	li	a1,1
8000431e:	f0424537          	lui	a0,0xf0424
80004322:	5fd020ef          	jal	8000711e <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off, 0, false);
80004326:	4701                	li	a4,0
80004328:	4681                	li	a3,0
8000432a:	4672                	lw	a2,28(sp)
8000432c:	4589                	li	a1,2
8000432e:	f0424537          	lui	a0,0xf0424
80004332:	5ed020ef          	jal	8000711e <pwmv2_set_shadow_val>

    duty_v = (uint32_t)((motor_reload * v_percent) / 100.0f);
80004336:	012007b7          	lui	a5,0x1200
8000433a:	0547a783          	lw	a5,84(a5) # 1200054 <motor_reload>
8000433e:	d017f753          	fcvt.s.wu	fa4,a5
80004342:	77a2                	flw	fa5,40(sp)
80004344:	10f77753          	fmul.s	fa4,fa4,fa5
80004348:	91c1a787          	flw	fa5,-1764(gp) # 800031b4 <.LC7>
8000434c:	18f777d3          	fdiv.s	fa5,fa4,fa5
80004350:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80004354:	cc3e                	sw	a5,24(sp)
    turn_on  = (motor_reload - duty_v) / 2;
80004356:	012007b7          	lui	a5,0x1200
8000435a:	0547a703          	lw	a4,84(a5) # 1200054 <motor_reload>
8000435e:	47e2                	lw	a5,24(sp)
80004360:	40f707b3          	sub	a5,a4,a5
80004364:	8385                	srli	a5,a5,0x1
80004366:	d03e                	sw	a5,32(sp)
    turn_off = (motor_reload + duty_v) / 2;
80004368:	012007b7          	lui	a5,0x1200
8000436c:	0547a703          	lw	a4,84(a5) # 1200054 <motor_reload>
80004370:	47e2                	lw	a5,24(sp)
80004372:	97ba                	add	a5,a5,a4
80004374:	8385                	srli	a5,a5,0x1
80004376:	ce3e                	sw	a5,28(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on, 0, false);
80004378:	4701                	li	a4,0
8000437a:	4681                	li	a3,0
8000437c:	5602                	lw	a2,32(sp)
8000437e:	458d                	li	a1,3
80004380:	f0424537          	lui	a0,0xf0424
80004384:	59b020ef          	jal	8000711e <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off, 0, false);
80004388:	4701                	li	a4,0
8000438a:	4681                	li	a3,0
8000438c:	4672                	lw	a2,28(sp)
8000438e:	4591                	li	a1,4
80004390:	f0424537          	lui	a0,0xf0424
80004394:	58b020ef          	jal	8000711e <pwmv2_set_shadow_val>

    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
80004398:	4581                	li	a1,0
8000439a:	f0424537          	lui	a0,0xf0424
8000439e:	3031                	jal	80003baa <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
800043a0:	4585                	li	a1,1
800043a2:	f0424537          	lui	a0,0xf0424
800043a6:	3011                	jal	80003baa <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
800043a8:	4589                	li	a1,2
800043aa:	f0424537          	lui	a0,0xf0424
800043ae:	ffcff0ef          	jal	80003baa <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
800043b2:	458d                	li	a1,3
800043b4:	f0424537          	lui	a0,0xf0424
800043b8:	ff2ff0ef          	jal	80003baa <pwmv2_disable_software_force>

    pwmv2_shadow_register_lock(MOTOR_PWM);
800043bc:	f0424537          	lui	a0,0xf0424
800043c0:	4db020ef          	jal	8000709a <pwmv2_shadow_register_lock>
    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
800043c4:	f0424537          	lui	a0,0xf0424
800043c8:	4bb020ef          	jal	80007082 <pwmv2_issue_shadow_register_lock_event>
}
800043cc:	0001                	nop
800043ce:	50f2                	lw	ra,60(sp)
800043d0:	6121                	addi	sp,sp,64
800043d2:	8082                	ret

Disassembly of section .text.ramp_target_speed:

800043d4 <ramp_target_speed>:
        isr_run_count++;
    }
}

// 通用斜坡给定函数 (双向软启动优化)
void ramp_target_speed(float final_target, float step) {
800043d4:	1101                	addi	sp,sp,-32
800043d6:	ce06                	sw	ra,28(sp)
800043d8:	cc22                	sw	s0,24(sp)
800043da:	ca26                	sw	s1,20(sp)
800043dc:	e62a                	fsw	fa0,12(sp)
800043de:	e42e                	fsw	fa1,8(sp)
    if (fabs(target_speed_rad_s - final_target) <= step) {
800043e0:	012007b7          	lui	a5,0x1200
800043e4:	04c7a707          	flw	fa4,76(a5) # 120004c <target_speed_rad_s>
800043e8:	67b2                	flw	fa5,12(sp)
800043ea:	08f777d3          	fsub.s	fa5,fa4,fa5
800043ee:	20f78553          	fmv.s	fa0,fa5
800043f2:	08d010ef          	jal	80005c7e <__extendsfdf2>
800043f6:	872a                	mv	a4,a0
800043f8:	87ae                	mv	a5,a1
800043fa:	853a                	mv	a0,a4
800043fc:	85be                	mv	a1,a5
800043fe:	1b5010ef          	jal	80005db2 <fabs>
80004402:	842a                	mv	s0,a0
80004404:	84ae                	mv	s1,a1
80004406:	6522                	flw	fa0,8(sp)
80004408:	077010ef          	jal	80005c7e <__extendsfdf2>
8000440c:	872a                	mv	a4,a0
8000440e:	87ae                	mv	a5,a1
80004410:	863a                	mv	a2,a4
80004412:	86be                	mv	a3,a5
80004414:	8522                	mv	a0,s0
80004416:	85a6                	mv	a1,s1
80004418:	76a010ef          	jal	80005b82 <__ledf2>
8000441c:	87aa                	mv	a5,a0
8000441e:	00f04863          	bgtz	a5,8000442e <.L141>
        target_speed_rad_s = final_target;
80004422:	012007b7          	lui	a5,0x1200
80004426:	67b2                	flw	fa5,12(sp)
80004428:	04f7a627          	fsw	fa5,76(a5) # 120004c <target_speed_rad_s>
    } else if (target_speed_rad_s < final_target) {
        target_speed_rad_s += step;
    } else {
        target_speed_rad_s -= step;
    }
}
8000442c:	a089                	j	8000446e <.L143>

8000442e <.L141>:
    } else if (target_speed_rad_s < final_target) {
8000442e:	012007b7          	lui	a5,0x1200
80004432:	04c7a787          	flw	fa5,76(a5) # 120004c <target_speed_rad_s>
80004436:	6732                	flw	fa4,12(sp)
80004438:	a0e797d3          	flt.s	a5,fa5,fa4
8000443c:	e391                	bnez	a5,80004440 <.L140>
8000443e:	a829                	j	80004458 <.L142>

80004440 <.L140>:
        target_speed_rad_s += step;
80004440:	012007b7          	lui	a5,0x1200
80004444:	04c7a707          	flw	fa4,76(a5) # 120004c <target_speed_rad_s>
80004448:	67a2                	flw	fa5,8(sp)
8000444a:	00f777d3          	fadd.s	fa5,fa4,fa5
8000444e:	012007b7          	lui	a5,0x1200
80004452:	04f7a627          	fsw	fa5,76(a5) # 120004c <target_speed_rad_s>
}
80004456:	a821                	j	8000446e <.L143>

80004458 <.L142>:
        target_speed_rad_s -= step;
80004458:	012007b7          	lui	a5,0x1200
8000445c:	04c7a707          	flw	fa4,76(a5) # 120004c <target_speed_rad_s>
80004460:	67a2                	flw	fa5,8(sp)
80004462:	08f777d3          	fsub.s	fa5,fa4,fa5
80004466:	012007b7          	lui	a5,0x1200
8000446a:	04f7a627          	fsw	fa5,76(a5) # 120004c <target_speed_rad_s>

8000446e <.L143>:
}
8000446e:	0001                	nop
80004470:	40f2                	lw	ra,28(sp)
80004472:	4462                	lw	s0,24(sp)
80004474:	44d2                	lw	s1,20(sp)
80004476:	6105                	addi	sp,sp,32
80004478:	8082                	ret

Disassembly of section .text._clean_up:

8000447a <_clean_up>:
#define MAIN_ENTRY main
#endif
extern int MAIN_ENTRY(void);

__attribute__((weak)) void _clean_up(void)
{
8000447a:	7139                	addi	sp,sp,-64

8000447c <.LBB18>:
 * @brief   Disable IRQ from interrupt controller
 *
 */
ATTR_ALWAYS_INLINE static inline void disable_irq_from_intc(void)
{
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
8000447c:	28b01793          	bseti	a5,zero,0xb
80004480:	3047b073          	csrc	mie,a5
}
80004484:	0001                	nop
80004486:	da02                	sw	zero,52(sp)
80004488:	d802                	sw	zero,48(sp)
8000448a:	e40007b7          	lui	a5,0xe4000
8000448e:	d63e                	sw	a5,44(sp)
80004490:	57d2                	lw	a5,52(sp)
80004492:	d43e                	sw	a5,40(sp)
80004494:	57c2                	lw	a5,48(sp)
80004496:	d23e                	sw	a5,36(sp)

80004498 <.LBB20>:
                                                           uint32_t target,
                                                           uint32_t threshold)
{
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
            HPM_PLIC_THRESHOLD_OFFSET +
            (target << HPM_PLIC_THRESHOLD_SHIFT_PER_TARGET));
80004498:	57a2                	lw	a5,40(sp)
8000449a:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_THRESHOLD_OFFSET +
8000449e:	57b2                	lw	a5,44(sp)
800044a0:	973e                	add	a4,a4,a5
800044a2:	002007b7          	lui	a5,0x200
800044a6:	97ba                	add	a5,a5,a4
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
800044a8:	d03e                	sw	a5,32(sp)
    *threshold_ptr = threshold;
800044aa:	5782                	lw	a5,32(sp)
800044ac:	5712                	lw	a4,36(sp)
800044ae:	c398                	sw	a4,0(a5)
}
800044b0:	0001                	nop

800044b2 <.LBE22>:
 * @param[in] threshold Threshold of IRQ can be serviced
 */
ATTR_ALWAYS_INLINE static inline void intc_set_threshold(uint32_t target, uint32_t threshold)
{
    __plic_set_threshold(HPM_PLIC_BASE, target, threshold);
}
800044b2:	0001                	nop

800044b4 <.LBB24>:
    /* clean up plic, it will help while debugging */
    disable_irq_from_intc();
    intc_m_set_threshold(0);
    for (uint32_t irq = 0; irq < 128; irq++) {
800044b4:	de02                	sw	zero,60(sp)
800044b6:	a82d                	j	800044f0 <.L2>

800044b8 <.L3>:
800044b8:	ce02                	sw	zero,28(sp)
800044ba:	57f2                	lw	a5,60(sp)
800044bc:	cc3e                	sw	a5,24(sp)
800044be:	e40007b7          	lui	a5,0xe4000
800044c2:	ca3e                	sw	a5,20(sp)
800044c4:	47f2                	lw	a5,28(sp)
800044c6:	c83e                	sw	a5,16(sp)
800044c8:	47e2                	lw	a5,24(sp)
800044ca:	c63e                	sw	a5,12(sp)

800044cc <.LBB25>:
                                                          uint32_t target,
                                                          uint32_t irq)
{
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
            HPM_PLIC_CLAIM_OFFSET +
            (target << HPM_PLIC_CLAIM_SHIFT_PER_TARGET));
800044cc:	47c2                	lw	a5,16(sp)
800044ce:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_CLAIM_OFFSET +
800044d2:	47d2                	lw	a5,20(sp)
800044d4:	973e                	add	a4,a4,a5
800044d6:	002007b7          	lui	a5,0x200
800044da:	0791                	addi	a5,a5,4 # 200004 <adc_buff+0x4>
800044dc:	97ba                	add	a5,a5,a4
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
800044de:	c43e                	sw	a5,8(sp)
    *claim_addr = irq;
800044e0:	47a2                	lw	a5,8(sp)
800044e2:	4732                	lw	a4,12(sp)
800044e4:	c398                	sw	a4,0(a5)
}
800044e6:	0001                	nop

800044e8 <.LBE27>:
 *
 */
ATTR_ALWAYS_INLINE static inline void intc_complete_irq(uint32_t target, uint32_t irq)
{
    __plic_complete_irq(HPM_PLIC_BASE, target, irq);
}
800044e8:	0001                	nop

800044ea <.LBE25>:
800044ea:	57f2                	lw	a5,60(sp)
800044ec:	0785                	addi	a5,a5,1
800044ee:	de3e                	sw	a5,60(sp)

800044f0 <.L2>:
800044f0:	5772                	lw	a4,60(sp)
800044f2:	07f00793          	li	a5,127
800044f6:	fce7f1e3          	bgeu	a5,a4,800044b8 <.L3>

800044fa <.LBB29>:
        intc_m_complete_irq(irq);
    }
    /* clear any bits left in plic enable register */
    for (uint32_t i = 0; i < 4; i++) {
800044fa:	dc02                	sw	zero,56(sp)
800044fc:	a821                	j	80004514 <.L4>

800044fe <.L5>:
        *(volatile uint32_t *)(HPM_PLIC_BASE + HPM_PLIC_ENABLE_OFFSET + (i << 2)) = 0;
800044fe:	57e2                	lw	a5,56(sp)
80004500:	00279713          	slli	a4,a5,0x2
80004504:	e40027b7          	lui	a5,0xe4002
80004508:	97ba                	add	a5,a5,a4
8000450a:	0007a023          	sw	zero,0(a5) # e4002000 <__FLASH_segment_end__+0x63002000>
    for (uint32_t i = 0; i < 4; i++) {
8000450e:	57e2                	lw	a5,56(sp)
80004510:	0785                	addi	a5,a5,1
80004512:	dc3e                	sw	a5,56(sp)

80004514 <.L4>:
80004514:	5762                	lw	a4,56(sp)
80004516:	478d                	li	a5,3
80004518:	fee7f3e3          	bgeu	a5,a4,800044fe <.L5>

8000451c <.LBE29>:
    }
}
8000451c:	0001                	nop
8000451e:	0001                	nop
80004520:	6121                	addi	sp,sp,64
80004522:	8082                	ret

Disassembly of section .text.syscall_handler:

80004524 <syscall_handler>:
__attribute__((weak)) void swi_isr(void)
{
}

__attribute__((weak)) void syscall_handler(long n, long a0, long a1, long a2, long a3)
{
80004524:	1101                	addi	sp,sp,-32
80004526:	ce2a                	sw	a0,28(sp)
80004528:	cc2e                	sw	a1,24(sp)
8000452a:	ca32                	sw	a2,20(sp)
8000452c:	c836                	sw	a3,16(sp)
8000452e:	c63a                	sw	a4,12(sp)
    (void) n;
    (void) a0;
    (void) a1;
    (void) a2;
    (void) a3;
}
80004530:	0001                	nop
80004532:	6105                	addi	sp,sp,32
80004534:	8082                	ret

Disassembly of section .text.system_init:

80004536 <system_init>:
#endif
    __plic_set_feature(HPM_PLIC_BASE, plic_feature);
}

__attribute__((weak)) void system_init(void)
{
80004536:	7179                	addi	sp,sp,-48
80004538:	d606                	sw	ra,44(sp)

8000453a <.LBB16>:
#ifndef CONFIG_NOT_ENALBE_ACCESS_TO_CYCLE_CSR
    uint32_t mcounteren = read_csr(CSR_MCOUNTEREN);
8000453a:	306027f3          	csrr	a5,mcounteren
8000453e:	ce3e                	sw	a5,28(sp)
80004540:	47f2                	lw	a5,28(sp)

80004542 <.LBE16>:
80004542:	cc3e                	sw	a5,24(sp)
    write_csr(CSR_MCOUNTEREN, mcounteren | 1); /* Enable MCYCLE */
80004544:	47e2                	lw	a5,24(sp)
80004546:	0017e793          	ori	a5,a5,1
8000454a:	30679073          	csrw	mcounteren,a5
8000454e:	47a1                	li	a5,8
80004550:	c83e                	sw	a5,16(sp)

80004552 <.LBB17>:
    return read_clear_csr(CSR_MSTATUS, mask);
80004552:	c602                	sw	zero,12(sp)
80004554:	47c2                	lw	a5,16(sp)
80004556:	3007b7f3          	csrrc	a5,mstatus,a5
8000455a:	c63e                	sw	a5,12(sp)
8000455c:	47b2                	lw	a5,12(sp)

8000455e <.LBE19>:
8000455e:	0001                	nop

80004560 <.LBB20>:
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
80004560:	28b01793          	bseti	a5,zero,0xb
80004564:	3047b073          	csrc	mie,a5
}
80004568:	0001                	nop

8000456a <.LBE20>:
    disable_irq_from_intc();
#ifdef USE_S_MODE_IRQ
    disable_s_irq_from_intc();
#endif

    enable_plic_feature();
8000456a:	330030ef          	jal	8000789a <enable_plic_feature>

8000456e <.LBB22>:
    set_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
8000456e:	28b01793          	bseti	a5,zero,0xb
80004572:	3047a073          	csrs	mie,a5
}
80004576:	0001                	nop
80004578:	47a1                	li	a5,8
8000457a:	ca3e                	sw	a5,20(sp)

8000457c <.LBB24>:
    set_csr(CSR_MSTATUS, mask);
8000457c:	47d2                	lw	a5,20(sp)
8000457e:	3007a073          	csrs	mstatus,a5
}
80004582:	0001                	nop

80004584 <.LBE24>:
#endif

#if defined(CONFIG_ENABLE_BPOR_RETENTION) && CONFIG_ENABLE_BPOR_RETENTION
    bpor_enable_reg_value_retention(HPM_BPOR);
#endif
}
80004584:	0001                	nop
80004586:	50b2                	lw	ra,44(sp)
80004588:	6145                	addi	sp,sp,48
8000458a:	8082                	ret

Disassembly of section .text.sysctl_resource_target_is_busy:

8000458c <sysctl_resource_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] resource target resource index
 * @return true if target resource is busy
 */
static inline bool sysctl_resource_target_is_busy(SYSCTL_Type *ptr, sysctl_resource_t resource)
{
8000458c:	1141                	addi	sp,sp,-16
8000458e:	c62a                	sw	a0,12(sp)
80004590:	87ae                	mv	a5,a1
80004592:	00f11523          	sh	a5,10(sp)
    return ptr->RESOURCE[resource] & SYSCTL_RESOURCE_LOC_BUSY_MASK;
80004596:	00a15783          	lhu	a5,10(sp)
8000459a:	4732                	lw	a4,12(sp)
8000459c:	078a                	slli	a5,a5,0x2
8000459e:	97ba                	add	a5,a5,a4
800045a0:	4398                	lw	a4,0(a5)
800045a2:	400007b7          	lui	a5,0x40000
800045a6:	8ff9                	and	a5,a5,a4
800045a8:	00f037b3          	snez	a5,a5
800045ac:	0ff7f793          	zext.b	a5,a5
}
800045b0:	853e                	mv	a0,a5
800045b2:	0141                	addi	sp,sp,16
800045b4:	8082                	ret

Disassembly of section .text.sysctl_config_clock:

800045b6 <sysctl_config_clock>:
    }
    return status_success;
}

hpm_stat_t sysctl_config_clock(SYSCTL_Type *ptr, clock_node_t node_index, clock_source_t source, uint32_t divide_by)
{
800045b6:	7179                	addi	sp,sp,-48
800045b8:	d606                	sw	ra,44(sp)
800045ba:	c62a                	sw	a0,12(sp)
800045bc:	87ae                	mv	a5,a1
800045be:	8732                	mv	a4,a2
800045c0:	c236                	sw	a3,4(sp)
800045c2:	00f105a3          	sb	a5,11(sp)
800045c6:	87ba                	mv	a5,a4
800045c8:	00f10523          	sb	a5,10(sp)
    uint32_t node = (uint32_t) node_index;
800045cc:	00b14783          	lbu	a5,11(sp)
800045d0:	ce3e                	sw	a5,28(sp)
    if (node >= clock_node_adc_start) {
800045d2:	4772                	lw	a4,28(sp)
800045d4:	04800793          	li	a5,72
800045d8:	00e7f463          	bgeu	a5,a4,800045e0 <.L103>
        return status_invalid_argument;
800045dc:	4789                	li	a5,2
800045de:	a095                	j	80004642 <.L104>

800045e0 <.L103>:
    }

    if (source >= clock_source_general_source_end) {
800045e0:	00a14703          	lbu	a4,10(sp)
800045e4:	479d                	li	a5,7
800045e6:	00e7f463          	bgeu	a5,a4,800045ee <.L105>
        return status_invalid_argument;
800045ea:	4789                	li	a5,2
800045ec:	a899                	j	80004642 <.L104>

800045ee <.L105>:
    }
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
800045ee:	4732                	lw	a4,12(sp)
800045f0:	47f2                	lw	a5,28(sp)
800045f2:	60078793          	addi	a5,a5,1536 # 40000600 <_extram_size+0x3e000600>
800045f6:	078a                	slli	a5,a5,0x2
800045f8:	97ba                	add	a5,a5,a4
800045fa:	439c                	lw	a5,0(a5)
800045fc:	8007f713          	andi	a4,a5,-2048
        (SYSCTL_CLOCK_MUX_SET(source) | SYSCTL_CLOCK_DIV_SET(divide_by - 1));
80004600:	00a14783          	lbu	a5,10(sp)
80004604:	07a2                	slli	a5,a5,0x8
80004606:	7007f693          	andi	a3,a5,1792
8000460a:	4792                	lw	a5,4(sp)
8000460c:	17fd                	addi	a5,a5,-1
8000460e:	0ff7f793          	zext.b	a5,a5
80004612:	8fd5                	or	a5,a5,a3
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
80004614:	8f5d                	or	a4,a4,a5
80004616:	46b2                	lw	a3,12(sp)
80004618:	47f2                	lw	a5,28(sp)
8000461a:	60078793          	addi	a5,a5,1536
8000461e:	078a                	slli	a5,a5,0x2
80004620:	97b6                	add	a5,a5,a3
80004622:	c398                	sw	a4,0(a5)
    while (sysctl_clock_target_is_busy(ptr, node)) {
80004624:	0001                	nop

80004626 <.L106>:
80004626:	45f2                	lw	a1,28(sp)
80004628:	4532                	lw	a0,12(sp)
8000462a:	29c030ef          	jal	800078c6 <sysctl_clock_target_is_busy>
8000462e:	87aa                	mv	a5,a0
80004630:	fbfd                	bnez	a5,80004626 <.L106>
    }
    if ((node == clock_node_cpu0) || (node == clock_node_cpu1)) {
80004632:	47f2                	lw	a5,28(sp)
80004634:	c789                	beqz	a5,8000463e <.L107>
80004636:	4772                	lw	a4,28(sp)
80004638:	4789                	li	a5,2
8000463a:	00f71363          	bne	a4,a5,80004640 <.L108>

8000463e <.L107>:
        clock_update_core_clock();
8000463e:	2eb9                	jal	8000499c <clock_update_core_clock>

80004640 <.L108>:
    }
    return status_success;
80004640:	4781                	li	a5,0

80004642 <.L104>:
}
80004642:	853e                	mv	a0,a5
80004644:	50b2                	lw	ra,44(sp)
80004646:	6145                	addi	sp,sp,48
80004648:	8082                	ret

Disassembly of section .text.hpm_csr_get_core_cycle:

8000464a <hpm_csr_get_core_cycle>:
 *          - in user mode if the device supports M/U mode
 *
 * @return CSR cycle value in 64-bit
 */
static inline uint64_t hpm_csr_get_core_cycle(void)
{
8000464a:	7179                	addi	sp,sp,-48

8000464c <.LBB2>:
    uint64_t result;
    uint32_t resultl_first = read_csr(CSR_CYCLE);
8000464c:	c0002f73          	rdcycle	t5
80004650:	d27a                	sw	t5,36(sp)
80004652:	5f12                	lw	t5,36(sp)

80004654 <.LBE2>:
80004654:	d07a                	sw	t5,32(sp)

80004656 <.LBB3>:
    uint32_t resulth = read_csr(CSR_CYCLEH);
80004656:	c8002f73          	rdcycleh	t5
8000465a:	ce7a                	sw	t5,28(sp)
8000465c:	4f72                	lw	t5,28(sp)

8000465e <.LBE3>:
8000465e:	cc7a                	sw	t5,24(sp)

80004660 <.LBB4>:
    uint32_t resultl_second = read_csr(CSR_CYCLE);
80004660:	c0002f73          	rdcycle	t5
80004664:	ca7a                	sw	t5,20(sp)
80004666:	4f52                	lw	t5,20(sp)

80004668 <.LBE4>:
80004668:	c87a                	sw	t5,16(sp)
    if (resultl_first < resultl_second) {
8000466a:	5f82                	lw	t6,32(sp)
8000466c:	4f42                	lw	t5,16(sp)
8000466e:	03eff263          	bgeu	t6,t5,80004692 <.L2>
        result = ((uint64_t)resulth << 32) | resultl_first; /* if CYCLE didn't roll over, return the value directly */
80004672:	47e2                	lw	a5,24(sp)
80004674:	8e3e                	mv	t3,a5
80004676:	4e81                	li	t4,0
80004678:	000e1693          	slli	a3,t3,0x0
8000467c:	4601                	li	a2,0
8000467e:	5782                	lw	a5,32(sp)
80004680:	883e                	mv	a6,a5
80004682:	4881                	li	a7,0
80004684:	010667b3          	or	a5,a2,a6
80004688:	d43e                	sw	a5,40(sp)
8000468a:	0116e7b3          	or	a5,a3,a7
8000468e:	d63e                	sw	a5,44(sp)
80004690:	a025                	j	800046b8 <.L3>

80004692 <.L2>:
    } else {
        resulth = read_csr(CSR_CYCLEH);
80004692:	c80026f3          	rdcycleh	a3
80004696:	c636                	sw	a3,12(sp)
80004698:	46b2                	lw	a3,12(sp)

8000469a <.LBE5>:
8000469a:	cc36                	sw	a3,24(sp)
        result = ((uint64_t)resulth << 32) | resultl_second; /* if CYCLE rolled over, need to get the CYCLEH again */
8000469c:	46e2                	lw	a3,24(sp)
8000469e:	8336                	mv	t1,a3
800046a0:	4381                	li	t2,0
800046a2:	00031793          	slli	a5,t1,0x0
800046a6:	4701                	li	a4,0
800046a8:	46c2                	lw	a3,16(sp)
800046aa:	8536                	mv	a0,a3
800046ac:	4581                	li	a1,0
800046ae:	00a766b3          	or	a3,a4,a0
800046b2:	d436                	sw	a3,40(sp)
800046b4:	8fcd                	or	a5,a5,a1
800046b6:	d63e                	sw	a5,44(sp)

800046b8 <.L3>:
    }
    return result;
800046b8:	5722                	lw	a4,40(sp)
800046ba:	57b2                	lw	a5,44(sp)
 }
800046bc:	853a                	mv	a0,a4
800046be:	85be                	mv	a1,a5
800046c0:	6145                	addi	sp,sp,48
800046c2:	8082                	ret

Disassembly of section .text.get_frequency_for_source:

800046c4 <get_frequency_for_source>:
    }
    return clk_freq;
}

uint32_t get_frequency_for_source(clock_source_t source)
{
800046c4:	7179                	addi	sp,sp,-48
800046c6:	d606                	sw	ra,44(sp)
800046c8:	87aa                	mv	a5,a0
800046ca:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
800046ce:	ce02                	sw	zero,28(sp)
    switch (source) {
800046d0:	00f14783          	lbu	a5,15(sp)
800046d4:	471d                	li	a4,7
800046d6:	08f76763          	bltu	a4,a5,80004764 <.L35>
800046da:	00279713          	slli	a4,a5,0x2
800046de:	9cc18793          	addi	a5,gp,-1588 # 80003264 <.L37>
800046e2:	97ba                	add	a5,a5,a4
800046e4:	439c                	lw	a5,0(a5)
800046e6:	8782                	jr	a5

800046e8 <.L44>:
    case clock_source_osc0_clk0:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
800046e8:	016e37b7          	lui	a5,0x16e3
800046ec:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
800046f0:	ce3e                	sw	a5,28(sp)
        break;
800046f2:	a89d                	j	80004768 <.L45>

800046f4 <.L43>:
    case clock_source_pll0_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk0);
800046f4:	4601                	li	a2,0
800046f6:	4581                	li	a1,0
800046f8:	f40c0537          	lui	a0,0xf40c0
800046fc:	6a2040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004700:	ce2a                	sw	a0,28(sp)
        break;
80004702:	a09d                	j	80004768 <.L45>

80004704 <.L42>:
    case clock_source_pll0_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk1);
80004704:	4605                	li	a2,1
80004706:	4581                	li	a1,0
80004708:	f40c0537          	lui	a0,0xf40c0
8000470c:	692040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004710:	ce2a                	sw	a0,28(sp)
        break;
80004712:	a899                	j	80004768 <.L45>

80004714 <.L41>:
    case clock_source_pll1_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk0);
80004714:	4601                	li	a2,0
80004716:	4585                	li	a1,1
80004718:	f40c0537          	lui	a0,0xf40c0
8000471c:	682040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004720:	ce2a                	sw	a0,28(sp)
        break;
80004722:	a099                	j	80004768 <.L45>

80004724 <.L40>:
    case clock_source_pll1_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk1);
80004724:	4605                	li	a2,1
80004726:	4585                	li	a1,1
80004728:	f40c0537          	lui	a0,0xf40c0
8000472c:	672040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004730:	ce2a                	sw	a0,28(sp)
        break;
80004732:	a81d                	j	80004768 <.L45>

80004734 <.L39>:
    case clock_source_pll1_clk2:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk2);
80004734:	4609                	li	a2,2
80004736:	4585                	li	a1,1
80004738:	f40c0537          	lui	a0,0xf40c0
8000473c:	662040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004740:	ce2a                	sw	a0,28(sp)
        break;
80004742:	a01d                	j	80004768 <.L45>

80004744 <.L38>:
    case clock_source_pll2_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk0);
80004744:	4601                	li	a2,0
80004746:	4589                	li	a1,2
80004748:	f40c0537          	lui	a0,0xf40c0
8000474c:	652040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004750:	ce2a                	sw	a0,28(sp)
        break;
80004752:	a819                	j	80004768 <.L45>

80004754 <.L36>:
    case clock_source_pll2_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk1);
80004754:	4605                	li	a2,1
80004756:	4589                	li	a1,2
80004758:	f40c0537          	lui	a0,0xf40c0
8000475c:	642040ef          	jal	80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>
80004760:	ce2a                	sw	a0,28(sp)
        break;
80004762:	a019                	j	80004768 <.L45>

80004764 <.L35>:
    default:
        clk_freq = 0UL;
80004764:	ce02                	sw	zero,28(sp)
        break;
80004766:	0001                	nop

80004768 <.L45>:
    }

    return clk_freq;
80004768:	47f2                	lw	a5,28(sp)
}
8000476a:	853e                	mv	a0,a5
8000476c:	50b2                	lw	ra,44(sp)
8000476e:	6145                	addi	sp,sp,48
80004770:	8082                	ret

Disassembly of section .text.get_frequency_for_ip_in_common_group:

80004772 <get_frequency_for_ip_in_common_group>:

static uint32_t get_frequency_for_ip_in_common_group(clock_node_t node)
{
80004772:	7139                	addi	sp,sp,-64
80004774:	de06                	sw	ra,60(sp)
80004776:	87aa                	mv	a5,a0
80004778:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
8000477c:	d602                	sw	zero,44(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(node);
8000477e:	00f14783          	lbu	a5,15(sp)
80004782:	d43e                	sw	a5,40(sp)

    if (node_or_instance < clock_node_end) {
80004784:	5722                	lw	a4,40(sp)
80004786:	04e00793          	li	a5,78
8000478a:	04e7e563          	bltu	a5,a4,800047d4 <.L48>

8000478e <.LBB6>:
        uint32_t clk_node = (uint32_t) node_or_instance;
8000478e:	57a2                	lw	a5,40(sp)
80004790:	d23e                	sw	a5,36(sp)

        uint32_t clk_div = 1UL + SYSCTL_CLOCK_DIV_GET(HPM_SYSCTL->CLOCK[clk_node]);
80004792:	f4000737          	lui	a4,0xf4000
80004796:	5792                	lw	a5,36(sp)
80004798:	60078793          	addi	a5,a5,1536
8000479c:	078a                	slli	a5,a5,0x2
8000479e:	97ba                	add	a5,a5,a4
800047a0:	439c                	lw	a5,0(a5)
800047a2:	0ff7f793          	zext.b	a5,a5
800047a6:	0785                	addi	a5,a5,1
800047a8:	d03e                	sw	a5,32(sp)
        clock_source_t clk_mux = (clock_source_t) SYSCTL_CLOCK_MUX_GET(HPM_SYSCTL->CLOCK[clk_node]);
800047aa:	f4000737          	lui	a4,0xf4000
800047ae:	5792                	lw	a5,36(sp)
800047b0:	60078793          	addi	a5,a5,1536
800047b4:	078a                	slli	a5,a5,0x2
800047b6:	97ba                	add	a5,a5,a4
800047b8:	439c                	lw	a5,0(a5)
800047ba:	83a1                	srli	a5,a5,0x8
800047bc:	8b9d                	andi	a5,a5,7
800047be:	00f10fa3          	sb	a5,31(sp)
        clk_freq = get_frequency_for_source(clk_mux) / clk_div;
800047c2:	01f14783          	lbu	a5,31(sp)
800047c6:	853e                	mv	a0,a5
800047c8:	3df5                	jal	800046c4 <get_frequency_for_source>
800047ca:	872a                	mv	a4,a0
800047cc:	5782                	lw	a5,32(sp)
800047ce:	02f757b3          	divu	a5,a4,a5
800047d2:	d63e                	sw	a5,44(sp)

800047d4 <.L48>:
    }
    return clk_freq;
800047d4:	57b2                	lw	a5,44(sp)
}
800047d6:	853e                	mv	a0,a5
800047d8:	50f2                	lw	ra,60(sp)
800047da:	6121                	addi	sp,sp,64
800047dc:	8082                	ret

Disassembly of section .text.get_frequency_for_i2s:

800047de <get_frequency_for_i2s>:
    }
    return clk_freq;
}

static uint32_t get_frequency_for_i2s(uint32_t instance)
{
800047de:	7179                	addi	sp,sp,-48
800047e0:	d606                	sw	ra,44(sp)
800047e2:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
800047e4:	ce02                	sw	zero,28(sp)
    clock_node_t node;
    uint32_t mux_in_reg;

    if (instance < I2S_INSTANCE_NUM) {
800047e6:	4732                	lw	a4,12(sp)
800047e8:	4785                	li	a5,1
800047ea:	04e7e763          	bltu	a5,a4,80004838 <.L56>
        mux_in_reg = SYSCTL_I2SCLK_MUX_GET(HPM_SYSCTL->I2SCLK[instance]);
800047ee:	f4000737          	lui	a4,0xf4000
800047f2:	47b2                	lw	a5,12(sp)
800047f4:	70478793          	addi	a5,a5,1796
800047f8:	078a                	slli	a5,a5,0x2
800047fa:	97ba                	add	a5,a5,a4
800047fc:	439c                	lw	a5,0(a5)
800047fe:	83a1                	srli	a5,a5,0x8
80004800:	8b85                	andi	a5,a5,1
80004802:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg == 0) {
80004804:	47d2                	lw	a5,20(sp)
80004806:	eb89                	bnez	a5,80004818 <.L57>
            node = clock_node_aud0 + instance;
80004808:	47b2                	lw	a5,12(sp)
8000480a:	0ff7f793          	zext.b	a5,a5
8000480e:	03578793          	addi	a5,a5,53
80004812:	00f10da3          	sb	a5,27(sp)
80004816:	a821                	j	8000482e <.L58>

80004818 <.L57>:
        } else if (instance == 0) {
80004818:	47b2                	lw	a5,12(sp)
8000481a:	e791                	bnez	a5,80004826 <.L59>
            node = clock_node_aud1;
8000481c:	03600793          	li	a5,54
80004820:	00f10da3          	sb	a5,27(sp)
80004824:	a029                	j	8000482e <.L58>

80004826 <.L59>:
        } else {
            node = clock_node_aud0;
80004826:	03500793          	li	a5,53
8000482a:	00f10da3          	sb	a5,27(sp)

8000482e <.L58>:
        }
        clk_freq = get_frequency_for_ip_in_common_group(node);
8000482e:	01b14783          	lbu	a5,27(sp)
80004832:	853e                	mv	a0,a5
80004834:	3f3d                	jal	80004772 <get_frequency_for_ip_in_common_group>
80004836:	ce2a                	sw	a0,28(sp)

80004838 <.L56>:
    }

    return clk_freq;
80004838:	47f2                	lw	a5,28(sp)
}
8000483a:	853e                	mv	a0,a5
8000483c:	50b2                	lw	ra,44(sp)
8000483e:	6145                	addi	sp,sp,48
80004840:	8082                	ret

Disassembly of section .text.clock_set_adc_source:

80004842 <clock_set_adc_source>:
    }
    return clk_divider;
}

hpm_stat_t clock_set_adc_source(clock_name_t clock_name, clk_src_t src)
{
80004842:	1101                	addi	sp,sp,-32
80004844:	c62a                	sw	a0,12(sp)
80004846:	87ae                	mv	a5,a1
80004848:	00f105a3          	sb	a5,11(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
8000484c:	47b2                	lw	a5,12(sp)
8000484e:	83a1                	srli	a5,a5,0x8
80004850:	0ff7f793          	zext.b	a5,a5
80004854:	ce3e                	sw	a5,28(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
80004856:	47b2                	lw	a5,12(sp)
80004858:	0ff7f793          	zext.b	a5,a5
8000485c:	cc3e                	sw	a5,24(sp)

    if ((clk_src_type != CLK_SRC_GROUP_ADC) || (node_or_instance >= ADC_INSTANCE_NUM)) {
8000485e:	4772                	lw	a4,28(sp)
80004860:	4785                	li	a5,1
80004862:	00f71663          	bne	a4,a5,8000486e <.L107>
80004866:	4762                	lw	a4,24(sp)
80004868:	478d                	li	a5,3
8000486a:	00e7f663          	bgeu	a5,a4,80004876 <.L108>

8000486e <.L107>:
        return status_clk_invalid;
8000486e:	6795                	lui	a5,0x5
80004870:	5f278793          	addi	a5,a5,1522 # 55f2 <__HEAPSIZE__+0x15f2>
80004874:	a899                	j	800048ca <.L109>

80004876 <.L108>:
    }

    if ((src < clk_adc_src_ana0) || (src > clk_adc_src_ahb0)) {
80004876:	00b14703          	lbu	a4,11(sp)
8000487a:	47bd                	li	a5,15
8000487c:	00e7f763          	bgeu	a5,a4,8000488a <.L110>
80004880:	00b14703          	lbu	a4,11(sp)
80004884:	47c5                	li	a5,17
80004886:	00e7f663          	bgeu	a5,a4,80004892 <.L111>

8000488a <.L110>:
        return status_clk_src_invalid;
8000488a:	6795                	lui	a5,0x5
8000488c:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
80004890:	a82d                	j	800048ca <.L109>

80004892 <.L111>:
    }

    uint32_t clk_src_index = GET_CLK_SRC_INDEX(src);
80004892:	00b14783          	lbu	a5,11(sp)
80004896:	8bbd                	andi	a5,a5,15
80004898:	ca3e                	sw	a5,20(sp)
    HPM_SYSCTL->ADCCLK[node_or_instance] =
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
8000489a:	f4000737          	lui	a4,0xf4000
8000489e:	47e2                	lw	a5,24(sp)
800048a0:	70078793          	addi	a5,a5,1792
800048a4:	078a                	slli	a5,a5,0x2
800048a6:	97ba                	add	a5,a5,a4
800048a8:	439c                	lw	a5,0(a5)
800048aa:	eff7f713          	andi	a4,a5,-257
800048ae:	47d2                	lw	a5,20(sp)
800048b0:	07a2                	slli	a5,a5,0x8
800048b2:	1007f793          	andi	a5,a5,256
    HPM_SYSCTL->ADCCLK[node_or_instance] =
800048b6:	f40006b7          	lui	a3,0xf4000
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
800048ba:	8f5d                	or	a4,a4,a5
    HPM_SYSCTL->ADCCLK[node_or_instance] =
800048bc:	47e2                	lw	a5,24(sp)
800048be:	70078793          	addi	a5,a5,1792
800048c2:	078a                	slli	a5,a5,0x2
800048c4:	97b6                	add	a5,a5,a3
800048c6:	c398                	sw	a4,0(a5)

    return status_success;
800048c8:	4781                	li	a5,0

800048ca <.L109>:
}
800048ca:	853e                	mv	a0,a5
800048cc:	6105                	addi	sp,sp,32
800048ce:	8082                	ret

Disassembly of section .text.clock_add_to_group:

800048d0 <clock_add_to_group>:
{
    switch_ip_clock(clock_name, CLOCK_OFF);
}

void clock_add_to_group(clock_name_t clock_name, uint32_t group)
{
800048d0:	7179                	addi	sp,sp,-48
800048d2:	d606                	sw	ra,44(sp)
800048d4:	c62a                	sw	a0,12(sp)
800048d6:	c42e                	sw	a1,8(sp)
    uint32_t resource = GET_CLK_RESOURCE_FROM_NAME(clock_name);
800048d8:	47b2                	lw	a5,12(sp)
800048da:	83c1                	srli	a5,a5,0x10
800048dc:	ce3e                	sw	a5,28(sp)

    if (resource < sysctl_resource_end) {
800048de:	4772                	lw	a4,28(sp)
800048e0:	17b00793          	li	a5,379
800048e4:	00e7ef63          	bltu	a5,a4,80004902 <.L155>
        sysctl_enable_group_resource(HPM_SYSCTL, group, resource, true);
800048e8:	47a2                	lw	a5,8(sp)
800048ea:	0ff7f793          	zext.b	a5,a5
800048ee:	4772                	lw	a4,28(sp)
800048f0:	08074733          	zext.h	a4,a4
800048f4:	4685                	li	a3,1
800048f6:	863a                	mv	a2,a4
800048f8:	85be                	mv	a1,a5
800048fa:	f4000537          	lui	a0,0xf4000
800048fe:	7f1020ef          	jal	800078ee <sysctl_enable_group_resource>

80004902 <.L155>:
    }
}
80004902:	0001                	nop
80004904:	50b2                	lw	ra,44(sp)
80004906:	6145                	addi	sp,sp,48
80004908:	8082                	ret

Disassembly of section .text.clock_cpu_delay_ms:

8000490a <clock_cpu_delay_ms>:
    while (hpm_csr_get_core_cycle() < expected_ticks) {
    }
}

void clock_cpu_delay_ms(uint32_t ms)
{
8000490a:	715d                	addi	sp,sp,-80
8000490c:	c686                	sw	ra,76(sp)
8000490e:	c4a2                	sw	s0,72(sp)
80004910:	c2a6                	sw	s1,68(sp)
80004912:	c0ca                	sw	s2,64(sp)
80004914:	de4e                	sw	s3,60(sp)
80004916:	dc52                	sw	s4,56(sp)
80004918:	da56                	sw	s5,52(sp)
8000491a:	d85a                	sw	s6,48(sp)
8000491c:	d65e                	sw	s7,44(sp)
8000491e:	c62a                	sw	a0,12(sp)
    uint64_t expected_ticks = hpm_csr_get_core_cycle() + (uint64_t)clock_get_core_clock_ticks_per_ms() * (uint64_t)ms;
80004920:	332d                	jal	8000464a <hpm_csr_get_core_cycle>
80004922:	8b2a                	mv	s6,a0
80004924:	8bae                	mv	s7,a1
80004926:	3be030ef          	jal	80007ce4 <clock_get_core_clock_ticks_per_ms>
8000492a:	87aa                	mv	a5,a0
8000492c:	8a3e                	mv	s4,a5
8000492e:	4a81                	li	s5,0
80004930:	47b2                	lw	a5,12(sp)
80004932:	893e                	mv	s2,a5
80004934:	4981                	li	s3,0
80004936:	032a8733          	mul	a4,s5,s2
8000493a:	034987b3          	mul	a5,s3,s4
8000493e:	97ba                	add	a5,a5,a4
80004940:	032a0733          	mul	a4,s4,s2
80004944:	032a34b3          	mulhu	s1,s4,s2
80004948:	843a                	mv	s0,a4
8000494a:	97a6                	add	a5,a5,s1
8000494c:	84be                	mv	s1,a5
8000494e:	008b0733          	add	a4,s6,s0
80004952:	86ba                	mv	a3,a4
80004954:	0166b6b3          	sltu	a3,a3,s6
80004958:	009b87b3          	add	a5,s7,s1
8000495c:	96be                	add	a3,a3,a5
8000495e:	87b6                	mv	a5,a3
80004960:	cc3a                	sw	a4,24(sp)
80004962:	ce3e                	sw	a5,28(sp)
    while (hpm_csr_get_core_cycle() < expected_ticks) {
80004964:	0001                	nop

80004966 <.L179>:
80004966:	31d5                	jal	8000464a <hpm_csr_get_core_cycle>
80004968:	872a                	mv	a4,a0
8000496a:	87ae                	mv	a5,a1
8000496c:	46f2                	lw	a3,28(sp)
8000496e:	863e                	mv	a2,a5
80004970:	fed66be3          	bltu	a2,a3,80004966 <.L179>
80004974:	46f2                	lw	a3,28(sp)
80004976:	863e                	mv	a2,a5
80004978:	00c69663          	bne	a3,a2,80004984 <.L181>
8000497c:	46e2                	lw	a3,24(sp)
8000497e:	87ba                	mv	a5,a4
80004980:	fed7e3e3          	bltu	a5,a3,80004966 <.L179>

80004984 <.L181>:
    }
}
80004984:	0001                	nop
80004986:	40b6                	lw	ra,76(sp)
80004988:	4426                	lw	s0,72(sp)
8000498a:	4496                	lw	s1,68(sp)
8000498c:	4906                	lw	s2,64(sp)
8000498e:	59f2                	lw	s3,60(sp)
80004990:	5a62                	lw	s4,56(sp)
80004992:	5ad2                	lw	s5,52(sp)
80004994:	5b42                	lw	s6,48(sp)
80004996:	5bb2                	lw	s7,44(sp)
80004998:	6161                	addi	sp,sp,80
8000499a:	8082                	ret

Disassembly of section .text.clock_update_core_clock:

8000499c <clock_update_core_clock>:

void clock_update_core_clock(void)
{
8000499c:	1101                	addi	sp,sp,-32
8000499e:	ce06                	sw	ra,28(sp)

800049a0 <.LBB14>:
    uint32_t hart_id = read_csr(CSR_MHARTID);
800049a0:	f14027f3          	csrr	a5,mhartid
800049a4:	c63e                	sw	a5,12(sp)
800049a6:	47b2                	lw	a5,12(sp)

800049a8 <.LBE14>:
800049a8:	c43e                	sw	a5,8(sp)
    clock_name_t cpu_clk_name = (hart_id == 1U) ? clock_cpu1 : clock_cpu0;
800049aa:	4722                	lw	a4,8(sp)
800049ac:	4785                	li	a5,1
800049ae:	00f71663          	bne	a4,a5,800049ba <.L183>
800049b2:	000807b7          	lui	a5,0x80
800049b6:	0789                	addi	a5,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
800049b8:	a011                	j	800049bc <.L184>

800049ba <.L183>:
800049ba:	4781                	li	a5,0

800049bc <.L184>:
800049bc:	c23e                	sw	a5,4(sp)
    hpm_core_clock = clock_get_frequency(cpu_clk_name);
800049be:	4512                	lw	a0,4(sp)
800049c0:	056030ef          	jal	80007a16 <clock_get_frequency>
800049c4:	872a                	mv	a4,a0
800049c6:	012007b7          	lui	a5,0x1200
800049ca:	04e7ae23          	sw	a4,92(a5) # 120005c <hpm_core_clock>
}
800049ce:	0001                	nop
800049d0:	40f2                	lw	ra,28(sp)
800049d2:	6105                	addi	sp,sp,32
800049d4:	8082                	ret

Disassembly of section .text.l1c_op:

800049d6 <l1c_op>:
                                             assert(address % HPM_L1C_CACHELINE_SIZE == 0); \
                                             assert(size % HPM_L1C_CACHELINE_SIZE == 0); \
                                        } while (0)

static void l1c_op(uint8_t opcode, uint32_t address, uint32_t size)
{
800049d6:	7179                	addi	sp,sp,-48
800049d8:	d622                	sw	s0,44(sp)
800049da:	87aa                	mv	a5,a0
800049dc:	c42e                	sw	a1,8(sp)
800049de:	c232                	sw	a2,4(sp)
800049e0:	00f107a3          	sb	a5,15(sp)
        l1c_cctl_address_cmd(opcode, address + i * HPM_L1C_CACHELINE_SIZE);
        tmp += HPM_L1C_CACHELINE_SIZE;
    }
#else
    register uint32_t next_address;
    next_address = address;
800049e4:	4422                	lw	s0,8(sp)
800049e6:	ce22                	sw	s0,28(sp)

800049e8 <.LBB41>:
    (uint32_t)(((x) << HPM_MCCTLBEGINADDR_WAY_SHIFT) & HPM_MCCTLBEGINADDR_WAY_MASK)

/* send IX command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_address(uint32_t address)
{
    write_csr(CSR_MCCTLBEGINADDR, address);
800049e8:	47f2                	lw	a5,28(sp)
800049ea:	7cb79073          	csrw	0x7cb,a5
}
800049ee:	0001                	nop

800049f0 <.LBE41>:
    l1c_cctl_address(next_address);
    while ((next_address < (address + size)) && (next_address >= address)) {
800049f0:	a005                	j	80004a10 <.L2>

800049f2 <.L5>:
800049f2:	00f14783          	lbu	a5,15(sp)
800049f6:	00f10ba3          	sb	a5,23(sp)

800049fa <.LBB43>:

/* send command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_cmd(uint8_t cmd)
{
    write_csr(CSR_MCCTLCOMMAND, cmd);
800049fa:	01714783          	lbu	a5,23(sp)
800049fe:	7cc79073          	csrw	0x7cc,a5
}
80004a02:	0001                	nop

80004a04 <.LBB45>:

ATTR_ALWAYS_INLINE static inline uint32_t l1c_cctl_get_address(void)
{
    return read_csr(CSR_MCCTLBEGINADDR);
80004a04:	7cb027f3          	csrr	a5,0x7cb
80004a08:	cc3e                	sw	a5,24(sp)
80004a0a:	47e2                	lw	a5,24(sp)

80004a0c <.LBE47>:
80004a0c:	0001                	nop

80004a0e <.LBE45>:
        l1c_cctl_cmd(opcode);
        next_address = l1c_cctl_get_address();
80004a0e:	843e                	mv	s0,a5

80004a10 <.L2>:
    while ((next_address < (address + size)) && (next_address >= address)) {
80004a10:	4722                	lw	a4,8(sp)
80004a12:	4792                	lw	a5,4(sp)
80004a14:	97ba                	add	a5,a5,a4
80004a16:	00f47563          	bgeu	s0,a5,80004a20 <.L6>
80004a1a:	47a2                	lw	a5,8(sp)
80004a1c:	fcf47be3          	bgeu	s0,a5,800049f2 <.L5>

80004a20 <.L6>:
    }
#endif
}
80004a20:	0001                	nop
80004a22:	5432                	lw	s0,44(sp)
80004a24:	6145                	addi	sp,sp,48
80004a26:	8082                	ret

Disassembly of section .text.l1c_dc_enable:

80004a28 <l1c_dc_enable>:

void l1c_dc_enable(void)
{
80004a28:	1101                	addi	sp,sp,-32
80004a2a:	ce06                	sw	ra,28(sp)

80004a2c <.LBB48>:
    return read_csr(CSR_MCACHE_CTL);
80004a2c:	7ca027f3          	csrr	a5,0x7ca
80004a30:	c63e                	sw	a5,12(sp)
80004a32:	47b2                	lw	a5,12(sp)

80004a34 <.LBE52>:
80004a34:	0001                	nop

80004a36 <.LBE50>:
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
80004a36:	8b89                	andi	a5,a5,2
80004a38:	00f037b3          	snez	a5,a5
80004a3c:	0ff7f793          	zext.b	a5,a5

80004a40 <.LBE48>:
    if (!l1c_dc_is_enabled()) {
80004a40:	0017c793          	xori	a5,a5,1
80004a44:	0ff7f793          	zext.b	a5,a5
80004a48:	c791                	beqz	a5,80004a54 <.L11>
#ifdef L1C_DC_DISABLE_WRITEAROUND_ON_ENABLE
        l1c_dc_disable_writearound();
#else
        l1c_dc_enable_writearound();
80004a4a:	2061                	jal	80004ad2 <l1c_dc_enable_writearound>
#endif
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DPREF_EN_MASK | HPM_MCACHE_CTL_DC_EN_MASK);
80004a4c:	40200793          	li	a5,1026
80004a50:	7ca7a073          	csrs	0x7ca,a5

80004a54 <.L11>:
    }
}
80004a54:	0001                	nop
80004a56:	40f2                	lw	ra,28(sp)
80004a58:	6105                	addi	sp,sp,32
80004a5a:	8082                	ret

Disassembly of section .text.l1c_ic_enable:

80004a5c <l1c_ic_enable>:
        clear_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_EN_MASK);
    }
}

void l1c_ic_enable(void)
{
80004a5c:	1141                	addi	sp,sp,-16

80004a5e <.LBB58>:
    return read_csr(CSR_MCACHE_CTL);
80004a5e:	7ca027f3          	csrr	a5,0x7ca
80004a62:	c63e                	sw	a5,12(sp)
80004a64:	47b2                	lw	a5,12(sp)

80004a66 <.LBE62>:
80004a66:	0001                	nop

80004a68 <.LBE60>:
    return l1c_get_control() & HPM_MCACHE_CTL_IC_EN_MASK;
80004a68:	8b85                	andi	a5,a5,1
80004a6a:	00f037b3          	snez	a5,a5
80004a6e:	0ff7f793          	zext.b	a5,a5

80004a72 <.LBE58>:
    if (!l1c_ic_is_enabled()) {
80004a72:	0017c793          	xori	a5,a5,1
80004a76:	0ff7f793          	zext.b	a5,a5
80004a7a:	c789                	beqz	a5,80004a84 <.L21>
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_IPREF_EN_MASK
80004a7c:	30100793          	li	a5,769
80004a80:	7ca7a073          	csrs	0x7ca,a5

80004a84 <.L21>:
                              | HPM_MCACHE_CTL_CCTL_SUEN_MASK
                              | HPM_MCACHE_CTL_IC_EN_MASK);
    }
}
80004a84:	0001                	nop
80004a86:	0141                	addi	sp,sp,16
80004a88:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate:

80004a8a <l1c_dc_invalidate>:
    ASSERT_ADDR_SIZE(address, size);
    l1c_op(HPM_L1C_CCTL_CMD_L1D_VA_UNLOCK, address, size);
}

void l1c_dc_invalidate(uint32_t address, uint32_t size)
{
80004a8a:	1101                	addi	sp,sp,-32
80004a8c:	ce06                	sw	ra,28(sp)
80004a8e:	c62a                	sw	a0,12(sp)
80004a90:	c42e                	sw	a1,8(sp)
    ASSERT_ADDR_SIZE(address, size);
80004a92:	47b2                	lw	a5,12(sp)
80004a94:	03f7f793          	andi	a5,a5,63
80004a98:	cb89                	beqz	a5,80004aaa <.L38>
80004a9a:	06900613          	li	a2,105
80004a9e:	cd018593          	addi	a1,gp,-816 # 80003568 <.LC0>
80004aa2:	d1018513          	addi	a0,gp,-752 # 800035a8 <.LC1>
80004aa6:	088010ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

80004aaa <.L38>:
80004aaa:	47a2                	lw	a5,8(sp)
80004aac:	03f7f793          	andi	a5,a5,63
80004ab0:	cb89                	beqz	a5,80004ac2 <.L39>
80004ab2:	06900613          	li	a2,105
80004ab6:	cd018593          	addi	a1,gp,-816 # 80003568 <.LC0>
80004aba:	d3818513          	addi	a0,gp,-712 # 800035d0 <.LC2>
80004abe:	070010ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

80004ac2 <.L39>:
    l1c_op(HPM_L1C_CCTL_CMD_L1D_VA_INVAL, address, size);
80004ac2:	4622                	lw	a2,8(sp)
80004ac4:	45b2                	lw	a1,12(sp)
80004ac6:	4501                	li	a0,0
80004ac8:	3739                	jal	800049d6 <l1c_op>
}
80004aca:	0001                	nop
80004acc:	40f2                	lw	ra,28(sp)
80004ace:	6105                	addi	sp,sp,32
80004ad0:	8082                	ret

Disassembly of section .text.l1c_dc_enable_writearound:

80004ad2 <l1c_dc_enable_writearound>:
    l1c_op(HPM_L1C_CCTL_CMD_L1I_VA_UNLOCK, address, size);
}

void l1c_dc_enable_writearound(void)
{
    set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_WAROUND_MASK);
80004ad2:	6799                	lui	a5,0x6
80004ad4:	7ca7a073          	csrs	0x7ca,a5
}
80004ad8:	0001                	nop
80004ada:	8082                	ret

Disassembly of section .text.sysctl_clock_set_preset:

80004adc <sysctl_clock_set_preset>:
 *
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] preset preset
 */
static inline void sysctl_clock_set_preset(SYSCTL_Type *ptr, sysctl_preset_t preset)
{
80004adc:	1141                	addi	sp,sp,-16
80004ade:	c62a                	sw	a0,12(sp)
80004ae0:	87ae                	mv	a5,a1
80004ae2:	00f105a3          	sb	a5,11(sp)
    ptr->GLOBAL00 = (ptr->GLOBAL00 & ~SYSCTL_GLOBAL00_MUX_MASK) | SYSCTL_GLOBAL00_MUX_SET(preset);
80004ae6:	4732                	lw	a4,12(sp)
80004ae8:	6789                	lui	a5,0x2
80004aea:	97ba                	add	a5,a5,a4
80004aec:	439c                	lw	a5,0(a5)
80004aee:	f007f713          	andi	a4,a5,-256
80004af2:	00b14783          	lbu	a5,11(sp)
80004af6:	8f5d                	or	a4,a4,a5
80004af8:	46b2                	lw	a3,12(sp)
80004afa:	6789                	lui	a5,0x2
80004afc:	97b6                	add	a5,a5,a3
80004afe:	c398                	sw	a4,0(a5)
}
80004b00:	0001                	nop
80004b02:	0141                	addi	sp,sp,16
80004b04:	8082                	ret

Disassembly of section .text.pllctlv2_xtal_set_rampup_time:

80004b06 <pllctlv2_xtal_set_rampup_time>:
 * @param [in] ptr Base address of the PLLCTLV2 peripheral
 * @param [in] rc24m_cycles Number of RC24M clock cycles for the ramp-up period
 * @note The ramp-up time affects how quickly the crystal oscillator reaches stable operation
 */
static inline void pllctlv2_xtal_set_rampup_time(PLLCTLV2_Type *ptr, uint32_t rc24m_cycles)
{
80004b06:	1141                	addi	sp,sp,-16
80004b08:	c62a                	sw	a0,12(sp)
80004b0a:	c42e                	sw	a1,8(sp)
    ptr->XTAL = (ptr->XTAL & ~PLLCTLV2_XTAL_RAMP_TIME_MASK) | PLLCTLV2_XTAL_RAMP_TIME_SET(rc24m_cycles);
80004b0c:	47b2                	lw	a5,12(sp)
80004b0e:	4398                	lw	a4,0(a5)
80004b10:	fff007b7          	lui	a5,0xfff00
80004b14:	8f7d                	and	a4,a4,a5
80004b16:	46a2                	lw	a3,8(sp)
80004b18:	001007b7          	lui	a5,0x100
80004b1c:	17fd                	addi	a5,a5,-1 # fffff <__AXI_SRAM_segment_size__+0x7ffff>
80004b1e:	8ff5                	and	a5,a5,a3
80004b20:	8f5d                	or	a4,a4,a5
80004b22:	47b2                	lw	a5,12(sp)
80004b24:	c398                	sw	a4,0(a5)
}
80004b26:	0001                	nop
80004b28:	0141                	addi	sp,sp,16
80004b2a:	8082                	ret

Disassembly of section .text.board_print_banner:

80004b2c <board_print_banner>:
    init_uart_pins(ptr);
    board_init_uart_clock(ptr);
}

void board_print_banner(void)
{
80004b2c:	d8010113          	addi	sp,sp,-640
80004b30:	26112e23          	sw	ra,636(sp)
    const uint8_t banner[] = { "\n\
80004b34:	e6418713          	addi	a4,gp,-412 # 800036fc <.LC14>
80004b38:	878a                	mv	a5,sp
80004b3a:	86ba                	mv	a3,a4
80004b3c:	26f00713          	li	a4,623
80004b40:	863a                	mv	a2,a4
80004b42:	85b6                	mv	a1,a3
80004b44:	853e                	mv	a0,a5
80004b46:	3c2010ef          	jal	80005f08 <memcpy>
\\__|  \\__|\\__|      \\__|     \\__|\\__| \\_______|\\__|       \\______/\n\
----------------------------------------------------------------------\n" };
#ifdef SDK_VERSION_STRING
    printf("hpm_sdk: %s\n", SDK_VERSION_STRING);
#endif
    printf("%s", banner);
80004b4a:	878a                	mv	a5,sp
80004b4c:	85be                	mv	a1,a5
80004b4e:	e6018513          	addi	a0,gp,-416 # 800036f8 <.LC15>
80004b52:	6c6010ef          	jal	80006218 <printf>
}
80004b56:	0001                	nop
80004b58:	27c12083          	lw	ra,636(sp)
80004b5c:	28010113          	addi	sp,sp,640
80004b60:	8082                	ret

Disassembly of section .text.board_init_clock:

80004b62 <board_init_clock>:

    pmp_config(&pmp_entry[0], index);
}

void board_init_clock(void)
{
80004b62:	1101                	addi	sp,sp,-32
80004b64:	ce06                	sw	ra,28(sp)
    uint32_t cpu0_freq = clock_get_frequency(clock_cpu0);
80004b66:	4501                	li	a0,0
80004b68:	6af020ef          	jal	80007a16 <clock_get_frequency>
80004b6c:	c62a                	sw	a0,12(sp)
    if (cpu0_freq == PLLCTL_SOC_PLL_REFCLK_FREQ) {
80004b6e:	4732                	lw	a4,12(sp)
80004b70:	016e37b7          	lui	a5,0x16e3
80004b74:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80004b78:	00f71d63          	bne	a4,a5,80004b92 <.L134>
        /* Configure the External OSC ramp-up time: ~9ms */
        pllctlv2_xtal_set_rampup_time(HPM_PLLCTLV2, 32ul * 1000ul * 9u);
80004b7c:	000467b7          	lui	a5,0x46
80004b80:	50078593          	addi	a1,a5,1280 # 46500 <__DLM_segment_size__+0x6500>
80004b84:	f40c0537          	lui	a0,0xf40c0
80004b88:	3fbd                	jal	80004b06 <pllctlv2_xtal_set_rampup_time>

        /* select clock setting preset1 */
        sysctl_clock_set_preset(HPM_SYSCTL, 2);
80004b8a:	4589                	li	a1,2
80004b8c:	f4000537          	lui	a0,0xf4000
80004b90:	37b1                	jal	80004adc <sysctl_clock_set_preset>

80004b92 <.L134>:
    }
    /* Add Clocks to group 0 */
    clock_add_to_group(clock_cpu0, 0);
80004b92:	4581                	li	a1,0
80004b94:	4501                	li	a0,0
80004b96:	3b2d                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_mchtmr0, 0);
80004b98:	4581                	li	a1,0
80004b9a:	010607b7          	lui	a5,0x1060
80004b9e:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004ba2:	333d                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_ahb0, 0);
80004ba4:	4581                	li	a1,0
80004ba6:	010007b7          	lui	a5,0x1000
80004baa:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80004bae:	330d                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_axif, 0);
80004bb0:	4581                	li	a1,0
80004bb2:	77c1                	lui	a5,0xffff0
80004bb4:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80004bb8:	3b21                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_axis, 0);
80004bba:	4581                	li	a1,0
80004bbc:	010107b7          	lui	a5,0x1010
80004bc0:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80004bc4:	3331                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_axic, 0);
80004bc6:	4581                	li	a1,0
80004bc8:	010207b7          	lui	a5,0x1020
80004bcc:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
80004bd0:	3301                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_axin, 0);
80004bd2:	4581                	li	a1,0
80004bd4:	010307b7          	lui	a5,0x1030
80004bd8:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
80004bdc:	39d5                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_rom0, 0);
80004bde:	4581                	li	a1,0
80004be0:	010407b7          	lui	a5,0x1040
80004be4:	60678513          	addi	a0,a5,1542 # 1040606 <_flash_size+0x40606>
80004be8:	31e5                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_xpi0, 0);
80004bea:	4581                	li	a1,0
80004bec:	016f07b7          	lui	a5,0x16f0
80004bf0:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
80004bf4:	39f1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_lmm0, 0);
80004bf6:	4581                	li	a1,0
80004bf8:	010517b7          	lui	a5,0x1051
80004bfc:	b0078513          	addi	a0,a5,-1280 # 1050b00 <_flash_size+0x50b00>
80004c00:	39c1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_lmm1, 0);
80004c02:	4581                	li	a1,0
80004c04:	010517b7          	lui	a5,0x1051
80004c08:	c0078513          	addi	a0,a5,-1024 # 1050c00 <_flash_size+0x50c00>
80004c0c:	31d1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_ram0, 0);
80004c0e:	4581                	li	a1,0
80004c10:	017107b7          	lui	a5,0x1710
80004c14:	50078513          	addi	a0,a5,1280 # 1710500 <__SHARE_RAM_segment_end__+0x410500>
80004c18:	3965                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_ram1, 0);
80004c1a:	4581                	li	a1,0
80004c1c:	017207b7          	lui	a5,0x1720
80004c20:	50178513          	addi	a0,a5,1281 # 1720501 <__SHARE_RAM_segment_end__+0x420501>
80004c24:	3175                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_hdma, 0);
80004c26:	4581                	li	a1,0
80004c28:	013b07b7          	lui	a5,0x13b0
80004c2c:	40078513          	addi	a0,a5,1024 # 13b0400 <__SHARE_RAM_segment_end__+0xb0400>
80004c30:	3145                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_xdma, 0);
80004c32:	4581                	li	a1,0
80004c34:	017307b7          	lui	a5,0x1730
80004c38:	60478513          	addi	a0,a5,1540 # 1730604 <__SHARE_RAM_segment_end__+0x430604>
80004c3c:	3951                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_gpio, 0);
80004c3e:	4581                	li	a1,0
80004c40:	013907b7          	lui	a5,0x1390
80004c44:	40078513          	addi	a0,a5,1024 # 1390400 <__SHARE_RAM_segment_end__+0x90400>
80004c48:	3161                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_ptpc, 0);
80004c4a:	4581                	li	a1,0
80004c4c:	015107b7          	lui	a5,0x1510
80004c50:	40078513          	addi	a0,a5,1024 # 1510400 <__SHARE_RAM_segment_end__+0x210400>
80004c54:	39b5                	jal	800048d0 <clock_add_to_group>
    /* Motor Related */
    clock_add_to_group(clock_qei0, 0);
80004c56:	4581                	li	a1,0
80004c58:	015207b7          	lui	a5,0x1520
80004c5c:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80004c60:	3985                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qei1, 0);
80004c62:	4581                	li	a1,0
80004c64:	015307b7          	lui	a5,0x1530
80004c68:	40078513          	addi	a0,a5,1024 # 1530400 <__SHARE_RAM_segment_end__+0x230400>
80004c6c:	3195                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qei2, 0);
80004c6e:	4581                	li	a1,0
80004c70:	015407b7          	lui	a5,0x1540
80004c74:	40078513          	addi	a0,a5,1024 # 1540400 <__SHARE_RAM_segment_end__+0x240400>
80004c78:	39a1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qei3, 0);
80004c7a:	4581                	li	a1,0
80004c7c:	015507b7          	lui	a5,0x1550
80004c80:	40078513          	addi	a0,a5,1024 # 1550400 <__SHARE_RAM_segment_end__+0x250400>
80004c84:	31b1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qeo0, 0);
80004c86:	4581                	li	a1,0
80004c88:	015607b7          	lui	a5,0x1560
80004c8c:	40078513          	addi	a0,a5,1024 # 1560400 <__SHARE_RAM_segment_end__+0x260400>
80004c90:	3181                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qeo1, 0);
80004c92:	4581                	li	a1,0
80004c94:	015707b7          	lui	a5,0x1570
80004c98:	40078513          	addi	a0,a5,1024 # 1570400 <__SHARE_RAM_segment_end__+0x270400>
80004c9c:	3915                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qeo2, 0);
80004c9e:	4581                	li	a1,0
80004ca0:	015807b7          	lui	a5,0x1580
80004ca4:	40078513          	addi	a0,a5,1024 # 1580400 <__SHARE_RAM_segment_end__+0x280400>
80004ca8:	3125                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_qeo3, 0);
80004caa:	4581                	li	a1,0
80004cac:	015907b7          	lui	a5,0x1590
80004cb0:	40078513          	addi	a0,a5,1024 # 1590400 <__SHARE_RAM_segment_end__+0x290400>
80004cb4:	3931                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_pwm0, 0);
80004cb6:	4581                	li	a1,0
80004cb8:	015a07b7          	lui	a5,0x15a0
80004cbc:	40078513          	addi	a0,a5,1024 # 15a0400 <__SHARE_RAM_segment_end__+0x2a0400>
80004cc0:	3901                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_pwm1, 0);
80004cc2:	4581                	li	a1,0
80004cc4:	015b07b7          	lui	a5,0x15b0
80004cc8:	40078513          	addi	a0,a5,1024 # 15b0400 <__SHARE_RAM_segment_end__+0x2b0400>
80004ccc:	3111                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_pwm2, 0);
80004cce:	4581                	li	a1,0
80004cd0:	015c07b7          	lui	a5,0x15c0
80004cd4:	40078513          	addi	a0,a5,1024 # 15c0400 <__SHARE_RAM_segment_end__+0x2c0400>
80004cd8:	3ee5                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_pwm3, 0);
80004cda:	4581                	li	a1,0
80004cdc:	015d07b7          	lui	a5,0x15d0
80004ce0:	40078513          	addi	a0,a5,1024 # 15d0400 <__SHARE_RAM_segment_end__+0x2d0400>
80004ce4:	36f5                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_rdc0, 0);
80004ce6:	4581                	li	a1,0
80004ce8:	015e07b7          	lui	a5,0x15e0
80004cec:	40078513          	addi	a0,a5,1024 # 15e0400 <__SHARE_RAM_segment_end__+0x2e0400>
80004cf0:	36c5                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_rdc1, 0);
80004cf2:	4581                	li	a1,0
80004cf4:	015f07b7          	lui	a5,0x15f0
80004cf8:	40078513          	addi	a0,a5,1024 # 15f0400 <__SHARE_RAM_segment_end__+0x2f0400>
80004cfc:	3ed1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_plb0, 0);
80004cfe:	4581                	li	a1,0
80004d00:	016207b7          	lui	a5,0x1620
80004d04:	40078513          	addi	a0,a5,1024 # 1620400 <__SHARE_RAM_segment_end__+0x320400>
80004d08:	36e1                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_sei0, 0);
80004d0a:	4581                	li	a1,0
80004d0c:	016307b7          	lui	a5,0x1630
80004d10:	40078513          	addi	a0,a5,1024 # 1630400 <__SHARE_RAM_segment_end__+0x330400>
80004d14:	3e75                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_mtg0, 0);
80004d16:	4581                	li	a1,0
80004d18:	016407b7          	lui	a5,0x1640
80004d1c:	40078513          	addi	a0,a5,1024 # 1640400 <__SHARE_RAM_segment_end__+0x340400>
80004d20:	3e45                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_mtg1, 0);
80004d22:	4581                	li	a1,0
80004d24:	016507b7          	lui	a5,0x1650
80004d28:	40078513          	addi	a0,a5,1024 # 1650400 <__SHARE_RAM_segment_end__+0x350400>
80004d2c:	3655                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_vsc0, 0);
80004d2e:	4581                	li	a1,0
80004d30:	016607b7          	lui	a5,0x1660
80004d34:	40078513          	addi	a0,a5,1024 # 1660400 <__SHARE_RAM_segment_end__+0x360400>
80004d38:	3e61                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_vsc1, 0);
80004d3a:	4581                	li	a1,0
80004d3c:	016707b7          	lui	a5,0x1670
80004d40:	40078513          	addi	a0,a5,1024 # 1670400 <__SHARE_RAM_segment_end__+0x370400>
80004d44:	3671                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_clc0, 0);
80004d46:	4581                	li	a1,0
80004d48:	016807b7          	lui	a5,0x1680
80004d4c:	40078513          	addi	a0,a5,1024 # 1680400 <__SHARE_RAM_segment_end__+0x380400>
80004d50:	3641                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_clc1, 0);
80004d52:	4581                	li	a1,0
80004d54:	016907b7          	lui	a5,0x1690
80004d58:	40078513          	addi	a0,a5,1024 # 1690400 <__SHARE_RAM_segment_end__+0x390400>
80004d5c:	3e95                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_emds, 0);
80004d5e:	4581                	li	a1,0
80004d60:	016a07b7          	lui	a5,0x16a0
80004d64:	40078513          	addi	a0,a5,1024 # 16a0400 <__SHARE_RAM_segment_end__+0x3a0400>
80004d68:	36a5                	jal	800048d0 <clock_add_to_group>
    /* Connect Group0 to CPU0 */
    clock_connect_group_to_cpu(0, 0);
80004d6a:	4581                	li	a1,0
80004d6c:	4501                	li	a0,0
80004d6e:	74b020ef          	jal	80007cb8 <clock_connect_group_to_cpu>

    /* Add the CPU1 clock to Group1 */
    clock_add_to_group(clock_cpu1, 1);
80004d72:	4585                	li	a1,1
80004d74:	000807b7          	lui	a5,0x80
80004d78:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004d7c:	3e91                	jal	800048d0 <clock_add_to_group>
    clock_add_to_group(clock_mchtmr1, 1);
80004d7e:	4585                	li	a1,1
80004d80:	010807b7          	lui	a5,0x1080
80004d84:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004d88:	36a1                	jal	800048d0 <clock_add_to_group>
    /* Connect Group1 to CPU1 */
    clock_connect_group_to_cpu(1, 1);
80004d8a:	4585                	li	a1,1
80004d8c:	4505                	li	a0,1
80004d8e:	72b020ef          	jal	80007cb8 <clock_connect_group_to_cpu>

    /* Bump up DCDC voltage to 1275mv */
    pcfg_dcdc_set_voltage(HPM_PCFG, 1275);
80004d92:	4fb00593          	li	a1,1275
80004d96:	f4104537          	lui	a0,0xf4104
80004d9a:	6ec040ef          	jal	80009486 <pcfg_dcdc_set_voltage>
    pcfg_dcdc_switch_to_dcm_mode(HPM_PCFG);
80004d9e:	f4104537          	lui	a0,0xf4104
80004da2:	1c9000ef          	jal	8000576a <pcfg_dcdc_switch_to_dcm_mode>

    /* Set CPU clock to 600MHz */
    clock_set_source_divider(clock_cpu0, clk_src_pll0_clk0, 1);
80004da6:	4605                	li	a2,1
80004da8:	4585                	li	a1,1
80004daa:	4501                	li	a0,0
80004dac:	629020ef          	jal	80007bd4 <clock_set_source_divider>
    clock_set_source_divider(clock_cpu1, clk_src_pll0_clk0, 1);
80004db0:	4605                	li	a2,1
80004db2:	4585                	li	a1,1
80004db4:	000807b7          	lui	a5,0x80
80004db8:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004dbc:	619020ef          	jal	80007bd4 <clock_set_source_divider>

    /* Configure mchtmr to 24MHz */
    clock_set_source_divider(clock_mchtmr0, clk_src_osc24m, 1);
80004dc0:	4605                	li	a2,1
80004dc2:	4581                	li	a1,0
80004dc4:	010607b7          	lui	a5,0x1060
80004dc8:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004dcc:	609020ef          	jal	80007bd4 <clock_set_source_divider>
    clock_set_source_divider(clock_mchtmr1, clk_src_osc24m, 1);
80004dd0:	4605                	li	a2,1
80004dd2:	4581                	li	a1,0
80004dd4:	010807b7          	lui	a5,0x1080
80004dd8:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004ddc:	5f9020ef          	jal	80007bd4 <clock_set_source_divider>

    clock_update_core_clock();
80004de0:	3e75                	jal	8000499c <clock_update_core_clock>
}
80004de2:	0001                	nop
80004de4:	40f2                	lw	ra,28(sp)
80004de6:	6105                	addi	sp,sp,32
80004de8:	8082                	ret

Disassembly of section .text.board_init_adc_clock:

80004dea <board_init_adc_clock>:
{
    init_adc16_pins();
}

uint32_t board_init_adc_clock(void *ptr, bool clk_src_bus)  /* motor system should be use clk_adc_src_ahb0 */
{
80004dea:	7179                	addi	sp,sp,-48
80004dec:	d606                	sw	ra,44(sp)
80004dee:	c62a                	sw	a0,12(sp)
80004df0:	87ae                	mv	a5,a1
80004df2:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80004df6:	ce02                	sw	zero,28(sp)

    if (ptr == (void *)HPM_ADC0) {
80004df8:	4732                	lw	a4,12(sp)
80004dfa:	f01007b7          	lui	a5,0xf0100
80004dfe:	04f71763          	bne	a4,a5,80004e4c <.L159>
        clock_add_to_group(clock_adc0, 0);
80004e02:	4581                	li	a1,0
80004e04:	013d07b7          	lui	a5,0x13d0
80004e08:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004e0c:	34d1                	jal	800048d0 <clock_add_to_group>
        if (clk_src_bus) {
80004e0e:	00b14783          	lbu	a5,11(sp)
80004e12:	cb81                	beqz	a5,80004e22 <.L160>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ahb0);
80004e14:	45c5                	li	a1,17
80004e16:	013d07b7          	lui	a5,0x13d0
80004e1a:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004e1e:	3415                	jal	80004842 <clock_set_adc_source>
80004e20:	a831                	j	80004e3c <.L161>

80004e22 <.L160>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ana0);
80004e22:	45c1                	li	a1,16
80004e24:	013d07b7          	lui	a5,0x13d0
80004e28:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004e2c:	3c19                	jal	80004842 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004e2e:	4611                	li	a2,4
80004e30:	458d                	li	a1,3
80004e32:	77c1                	lui	a5,0xffff0
80004e34:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004e38:	59d020ef          	jal	80007bd4 <clock_set_source_divider>

80004e3c <.L161>:
        }
        freq = clock_get_frequency(clock_adc0);
80004e3c:	013d07b7          	lui	a5,0x13d0
80004e40:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004e44:	3d3020ef          	jal	80007a16 <clock_get_frequency>
80004e48:	ce2a                	sw	a0,28(sp)
80004e4a:	a8f5                	j	80004f46 <.L162>

80004e4c <.L159>:
    } else if (ptr == (void *)HPM_ADC1) {
80004e4c:	4732                	lw	a4,12(sp)
80004e4e:	f01047b7          	lui	a5,0xf0104
80004e52:	04f71763          	bne	a4,a5,80004ea0 <.L163>
        clock_add_to_group(clock_adc1, 0);
80004e56:	4581                	li	a1,0
80004e58:	013e07b7          	lui	a5,0x13e0
80004e5c:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e60:	3c85                	jal	800048d0 <clock_add_to_group>
        if (clk_src_bus) {
80004e62:	00b14783          	lbu	a5,11(sp)
80004e66:	cb81                	beqz	a5,80004e76 <.L164>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ahb0);
80004e68:	45c5                	li	a1,17
80004e6a:	013e07b7          	lui	a5,0x13e0
80004e6e:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e72:	3ac1                	jal	80004842 <clock_set_adc_source>
80004e74:	a831                	j	80004e90 <.L165>

80004e76 <.L164>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ana1);
80004e76:	45c1                	li	a1,16
80004e78:	013e07b7          	lui	a5,0x13e0
80004e7c:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e80:	32c9                	jal	80004842 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004e82:	4611                	li	a2,4
80004e84:	458d                	li	a1,3
80004e86:	77c1                	lui	a5,0xffff0
80004e88:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004e8c:	549020ef          	jal	80007bd4 <clock_set_source_divider>

80004e90 <.L165>:
        }
        freq = clock_get_frequency(clock_adc1);
80004e90:	013e07b7          	lui	a5,0x13e0
80004e94:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e98:	37f020ef          	jal	80007a16 <clock_get_frequency>
80004e9c:	ce2a                	sw	a0,28(sp)
80004e9e:	a065                	j	80004f46 <.L162>

80004ea0 <.L163>:
    } else if (ptr == (void *)HPM_ADC2) {
80004ea0:	4732                	lw	a4,12(sp)
80004ea2:	f01087b7          	lui	a5,0xf0108
80004ea6:	04f71763          	bne	a4,a5,80004ef4 <.L166>
        clock_add_to_group(clock_adc2, 0);
80004eaa:	4581                	li	a1,0
80004eac:	013f07b7          	lui	a5,0x13f0
80004eb0:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004eb4:	3c31                	jal	800048d0 <clock_add_to_group>
        if (clk_src_bus) {
80004eb6:	00b14783          	lbu	a5,11(sp)
80004eba:	cb81                	beqz	a5,80004eca <.L167>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ahb0);
80004ebc:	45c5                	li	a1,17
80004ebe:	013f07b7          	lui	a5,0x13f0
80004ec2:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004ec6:	3ab5                	jal	80004842 <clock_set_adc_source>
80004ec8:	a831                	j	80004ee4 <.L168>

80004eca <.L167>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ana2);
80004eca:	45c1                	li	a1,16
80004ecc:	013f07b7          	lui	a5,0x13f0
80004ed0:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004ed4:	32bd                	jal	80004842 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004ed6:	4611                	li	a2,4
80004ed8:	458d                	li	a1,3
80004eda:	77c1                	lui	a5,0xffff0
80004edc:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004ee0:	4f5020ef          	jal	80007bd4 <clock_set_source_divider>

80004ee4 <.L168>:
        }
        freq = clock_get_frequency(clock_adc2);
80004ee4:	013f07b7          	lui	a5,0x13f0
80004ee8:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004eec:	32b020ef          	jal	80007a16 <clock_get_frequency>
80004ef0:	ce2a                	sw	a0,28(sp)
80004ef2:	a891                	j	80004f46 <.L162>

80004ef4 <.L166>:
    } else if (ptr == (void *)HPM_ADC3) {
80004ef4:	4732                	lw	a4,12(sp)
80004ef6:	f010c7b7          	lui	a5,0xf010c
80004efa:	04f71663          	bne	a4,a5,80004f46 <.L162>
        clock_add_to_group(clock_adc3, 0);
80004efe:	4581                	li	a1,0
80004f00:	014007b7          	lui	a5,0x1400
80004f04:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004f08:	32e1                	jal	800048d0 <clock_add_to_group>
        if (clk_src_bus) {
80004f0a:	00b14783          	lbu	a5,11(sp)
80004f0e:	cb81                	beqz	a5,80004f1e <.L169>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ahb0);
80004f10:	45c5                	li	a1,17
80004f12:	014007b7          	lui	a5,0x1400
80004f16:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004f1a:	3225                	jal	80004842 <clock_set_adc_source>
80004f1c:	a831                	j	80004f38 <.L170>

80004f1e <.L169>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ana3);
80004f1e:	45c1                	li	a1,16
80004f20:	014007b7          	lui	a5,0x1400
80004f24:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004f28:	3a29                	jal	80004842 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004f2a:	4611                	li	a2,4
80004f2c:	458d                	li	a1,3
80004f2e:	77c1                	lui	a5,0xffff0
80004f30:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004f34:	4a1020ef          	jal	80007bd4 <clock_set_source_divider>

80004f38 <.L170>:
        }
        freq = clock_get_frequency(clock_adc3);
80004f38:	014007b7          	lui	a5,0x1400
80004f3c:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004f40:	2d7020ef          	jal	80007a16 <clock_get_frequency>
80004f44:	ce2a                	sw	a0,28(sp)

80004f46 <.L162>:
    } else {
        ;
    }

    return freq;
80004f46:	47f2                	lw	a5,28(sp)
}
80004f48:	853e                	mv	a0,a5
80004f4a:	50b2                	lw	ra,44(sp)
80004f4c:	6145                	addi	sp,sp,48
80004f4e:	8082                	ret

Disassembly of section .text.uart_init:

80004f50 <uart_init>:
    }
    return false;
}

hpm_stat_t uart_init(UART_Type *ptr, uart_config_t *config)
{
80004f50:	7179                	addi	sp,sp,-48
80004f52:	d606                	sw	ra,44(sp)
80004f54:	c62a                	sw	a0,12(sp)
80004f56:	c42e                	sw	a1,8(sp)
    uint32_t tmp;
    uint8_t osc;
    uint16_t div;

    /* disable all interrupts */
    ptr->IER = 0;
80004f58:	47b2                	lw	a5,12(sp)
80004f5a:	0207a223          	sw	zero,36(a5)
    /* Set DLAB to 1 */
    ptr->LCR |= UART_LCR_DLAB_MASK;
80004f5e:	47b2                	lw	a5,12(sp)
80004f60:	57dc                	lw	a5,44(a5)
80004f62:	0807e713          	ori	a4,a5,128
80004f66:	47b2                	lw	a5,12(sp)
80004f68:	d7d8                	sw	a4,44(a5)

    if (!uart_calculate_baudrate(config->src_freq_in_hz, config->baudrate, &div, &osc)) {
80004f6a:	47a2                	lw	a5,8(sp)
80004f6c:	4398                	lw	a4,0(a5)
80004f6e:	47a2                	lw	a5,8(sp)
80004f70:	43dc                	lw	a5,4(a5)
80004f72:	01b10693          	addi	a3,sp,27
80004f76:	0830                	addi	a2,sp,24
80004f78:	85be                	mv	a1,a5
80004f7a:	853a                	mv	a0,a4
80004f7c:	4b2030ef          	jal	8000842e <uart_calculate_baudrate>
80004f80:	87aa                	mv	a5,a0
80004f82:	0017c793          	xori	a5,a5,1
80004f86:	0ff7f793          	zext.b	a5,a5
80004f8a:	c781                	beqz	a5,80004f92 <.L27>
        return status_uart_no_suitable_baudrate_parameter_found;
80004f8c:	3e900793          	li	a5,1001
80004f90:	a251                	j	80005114 <.L44>

80004f92 <.L27>:
    }
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004f92:	47b2                	lw	a5,12(sp)
80004f94:	4bdc                	lw	a5,20(a5)
80004f96:	fe07f713          	andi	a4,a5,-32
        | UART_OSCR_OSC_SET(osc);
80004f9a:	01b14783          	lbu	a5,27(sp)
80004f9e:	8bfd                	andi	a5,a5,31
80004fa0:	8f5d                	or	a4,a4,a5
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004fa2:	47b2                	lw	a5,12(sp)
80004fa4:	cbd8                	sw	a4,20(a5)
    ptr->DLL = UART_DLL_DLL_SET(div >> 0);
80004fa6:	01815783          	lhu	a5,24(sp)
80004faa:	0ff7f713          	zext.b	a4,a5
80004fae:	47b2                	lw	a5,12(sp)
80004fb0:	d398                	sw	a4,32(a5)
    ptr->DLM = UART_DLM_DLM_SET(div >> 8);
80004fb2:	01815783          	lhu	a5,24(sp)
80004fb6:	83a1                	srli	a5,a5,0x8
80004fb8:	0807c7b3          	zext.h	a5,a5
80004fbc:	0ff7f713          	zext.b	a4,a5
80004fc0:	47b2                	lw	a5,12(sp)
80004fc2:	d3d8                	sw	a4,36(a5)

    /* DLAB bit needs to be cleared once baudrate is configured */
    tmp = ptr->LCR & (~UART_LCR_DLAB_MASK);
80004fc4:	47b2                	lw	a5,12(sp)
80004fc6:	57dc                	lw	a5,44(a5)
80004fc8:	f7f7f793          	andi	a5,a5,-129
80004fcc:	ce3e                	sw	a5,28(sp)

    tmp &= ~(UART_LCR_SPS_MASK | UART_LCR_EPS_MASK | UART_LCR_PEN_MASK);
80004fce:	47f2                	lw	a5,28(sp)
80004fd0:	fc77f793          	andi	a5,a5,-57
80004fd4:	ce3e                	sw	a5,28(sp)
    switch (config->parity) {
80004fd6:	47a2                	lw	a5,8(sp)
80004fd8:	00a7c783          	lbu	a5,10(a5)
80004fdc:	4711                	li	a4,4
80004fde:	02f76d63          	bltu	a4,a5,80005018 <.L29>
80004fe2:	00279713          	slli	a4,a5,0x2
80004fe6:	a2418793          	addi	a5,gp,-1500 # 800032bc <.L31>
80004fea:	97ba                	add	a5,a5,a4
80004fec:	439c                	lw	a5,0(a5)
80004fee:	8782                	jr	a5

80004ff0 <.L34>:
    case parity_none:
        break;
    case parity_odd:
        tmp |= UART_LCR_PEN_MASK;
80004ff0:	47f2                	lw	a5,28(sp)
80004ff2:	0087e793          	ori	a5,a5,8
80004ff6:	ce3e                	sw	a5,28(sp)
        break;
80004ff8:	a01d                	j	8000501e <.L36>

80004ffa <.L33>:
    case parity_even:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_EPS_MASK;
80004ffa:	47f2                	lw	a5,28(sp)
80004ffc:	0187e793          	ori	a5,a5,24
80005000:	ce3e                	sw	a5,28(sp)
        break;
80005002:	a831                	j	8000501e <.L36>

80005004 <.L32>:
    case parity_always_1:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_SPS_MASK;
80005004:	47f2                	lw	a5,28(sp)
80005006:	0287e793          	ori	a5,a5,40
8000500a:	ce3e                	sw	a5,28(sp)
        break;
8000500c:	a809                	j	8000501e <.L36>

8000500e <.L30>:
    case parity_always_0:
        tmp |= UART_LCR_EPS_MASK | UART_LCR_PEN_MASK
8000500e:	47f2                	lw	a5,28(sp)
80005010:	0387e793          	ori	a5,a5,56
80005014:	ce3e                	sw	a5,28(sp)
            | UART_LCR_SPS_MASK;
        break;
80005016:	a021                	j	8000501e <.L36>

80005018 <.L29>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
80005018:	4789                	li	a5,2
8000501a:	a8ed                	j	80005114 <.L44>

8000501c <.L45>:
        break;
8000501c:	0001                	nop

8000501e <.L36>:
    }

    tmp &= ~(UART_LCR_STB_MASK | UART_LCR_WLS_MASK);
8000501e:	47f2                	lw	a5,28(sp)
80005020:	9be1                	andi	a5,a5,-8
80005022:	ce3e                	sw	a5,28(sp)
    switch (config->num_of_stop_bits) {
80005024:	47a2                	lw	a5,8(sp)
80005026:	0087c783          	lbu	a5,8(a5)
8000502a:	4709                	li	a4,2
8000502c:	00e78e63          	beq	a5,a4,80005048 <.L37>
80005030:	4709                	li	a4,2
80005032:	02f74663          	blt	a4,a5,8000505e <.L38>
80005036:	c795                	beqz	a5,80005062 <.L46>
80005038:	4705                	li	a4,1
8000503a:	02e79263          	bne	a5,a4,8000505e <.L38>
    case stop_bits_1:
        break;
    case stop_bits_1_5:
        tmp |= UART_LCR_STB_MASK;
8000503e:	47f2                	lw	a5,28(sp)
80005040:	0047e793          	ori	a5,a5,4
80005044:	ce3e                	sw	a5,28(sp)
        break;
80005046:	a839                	j	80005064 <.L41>

80005048 <.L37>:
    case stop_bits_2:
        if (config->word_length < word_length_6_bits) {
80005048:	47a2                	lw	a5,8(sp)
8000504a:	0097c783          	lbu	a5,9(a5)
8000504e:	e399                	bnez	a5,80005054 <.L42>
            /* invalid configuration */
            return status_invalid_argument;
80005050:	4789                	li	a5,2
80005052:	a0c9                	j	80005114 <.L44>

80005054 <.L42>:
        }
        tmp |= UART_LCR_STB_MASK;
80005054:	47f2                	lw	a5,28(sp)
80005056:	0047e793          	ori	a5,a5,4
8000505a:	ce3e                	sw	a5,28(sp)
        break;
8000505c:	a021                	j	80005064 <.L41>

8000505e <.L38>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
8000505e:	4789                	li	a5,2
80005060:	a855                	j	80005114 <.L44>

80005062 <.L46>:
        break;
80005062:	0001                	nop

80005064 <.L41>:
    }

    ptr->LCR = tmp | UART_LCR_WLS_SET(config->word_length);
80005064:	47a2                	lw	a5,8(sp)
80005066:	0097c783          	lbu	a5,9(a5)
8000506a:	0037f713          	andi	a4,a5,3
8000506e:	47f2                	lw	a5,28(sp)
80005070:	8f5d                	or	a4,a4,a5
80005072:	47b2                	lw	a5,12(sp)
80005074:	d7d8                	sw	a4,44(a5)

#if defined(HPM_IP_FEATURE_UART_FINE_FIFO_THRLD) && (HPM_IP_FEATURE_UART_FINE_FIFO_THRLD == 1)
    /* reset TX and RX fifo */
    ptr->FCRR = UART_FCRR_TFIFORST_MASK | UART_FCRR_RFIFORST_MASK;
80005076:	47b2                	lw	a5,12(sp)
80005078:	4719                	li	a4,6
8000507a:	cf98                	sw	a4,24(a5)
    /* Enable FIFO */
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
        | UART_FCRR_FIFOE_SET(config->fifo_enable)
8000507c:	47a2                	lw	a5,8(sp)
8000507e:	00e7c783          	lbu	a5,14(a5)
80005082:	86be                	mv	a3,a5
        | UART_FCRR_TFIFOT4_SET(config->tx_fifo_level)
80005084:	47a2                	lw	a5,8(sp)
80005086:	00b7c783          	lbu	a5,11(a5)
8000508a:	01079713          	slli	a4,a5,0x10
8000508e:	001f07b7          	lui	a5,0x1f0
80005092:	8ff9                	and	a5,a5,a4
80005094:	00f6e733          	or	a4,a3,a5
        | UART_FCRR_RFIFOT4_SET(config->rx_fifo_level)
80005098:	47a2                	lw	a5,8(sp)
8000509a:	00c7c783          	lbu	a5,12(a5) # 1f000c <__AXI_SRAM_segment_size__+0x17000c>
8000509e:	00879693          	slli	a3,a5,0x8
800050a2:	6789                	lui	a5,0x2
800050a4:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
800050a8:	8ff5                	and	a5,a5,a3
800050aa:	8f5d                	or	a4,a4,a5
#if defined(HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT) && (HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT == 1)
        | UART_FCRR_TMOUT_RXDMA_DIS_MASK /**< disable RX timeout trigger dma */
#endif
        | UART_FCRR_DMAE_SET(config->dma_enable);
800050ac:	47a2                	lw	a5,8(sp)
800050ae:	00d7c783          	lbu	a5,13(a5)
800050b2:	078e                	slli	a5,a5,0x3
800050b4:	8ba1                	andi	a5,a5,8
800050b6:	8f5d                	or	a4,a4,a5
800050b8:	008007b7          	lui	a5,0x800
800050bc:	8f5d                	or	a4,a4,a5
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
800050be:	47b2                	lw	a5,12(sp)
800050c0:	cf98                	sw	a4,24(a5)
    ptr->FCR = tmp;
    /* store FCR register value */
    ptr->GPR = tmp;
#endif

    uart_modem_config(ptr, &config->modem_config);
800050c2:	47a2                	lw	a5,8(sp)
800050c4:	07bd                	addi	a5,a5,15 # 80000f <__DLM_segment_end__+0x5c000f>
800050c6:	85be                	mv	a1,a5
800050c8:	4532                	lw	a0,12(sp)
800050ca:	260030ef          	jal	8000832a <uart_modem_config>

#if defined(HPM_IP_FEATURE_UART_RX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_RX_IDLE_DETECT == 1)
    uart_init_rxline_idle_detection(ptr, config->rxidle_config);
800050ce:	47a2                	lw	a5,8(sp)
800050d0:	0127d703          	lhu	a4,18(a5)
800050d4:	0147d783          	lhu	a5,20(a5)
800050d8:	07c2                	slli	a5,a5,0x10
800050da:	8fd9                	or	a5,a5,a4
800050dc:	873e                	mv	a4,a5
800050de:	85ba                	mv	a1,a4
800050e0:	4532                	lw	a0,12(sp)
800050e2:	5f0030ef          	jal	800086d2 <uart_init_rxline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
    uart_init_txline_idle_detection(ptr, config->txidle_config);
800050e6:	47a2                	lw	a5,8(sp)
800050e8:	0167d703          	lhu	a4,22(a5)
800050ec:	0187d783          	lhu	a5,24(a5)
800050f0:	07c2                	slli	a5,a5,0x10
800050f2:	8fd9                	or	a5,a5,a4
800050f4:	873e                	mv	a4,a5
800050f6:	85ba                	mv	a1,a4
800050f8:	4532                	lw	a0,12(sp)
800050fa:	2885                	jal	8000516a <uart_init_txline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_RX_EN) && (HPM_IP_FEATURE_UART_RX_EN == 1)
    if (config->rx_enable) {
800050fc:	47a2                	lw	a5,8(sp)
800050fe:	01a7c783          	lbu	a5,26(a5)
80005102:	cb81                	beqz	a5,80005112 <.L43>
        ptr->IDLE_CFG |= UART_IDLE_CFG_RXEN_MASK;
80005104:	47b2                	lw	a5,12(sp)
80005106:	43d8                	lw	a4,4(a5)
80005108:	28b01793          	bseti	a5,zero,0xb
8000510c:	8f5d                	or	a4,a4,a5
8000510e:	47b2                	lw	a5,12(sp)
80005110:	c3d8                	sw	a4,4(a5)

80005112 <.L43>:
    }
#endif
    return status_success;
80005112:	4781                	li	a5,0

80005114 <.L44>:
}
80005114:	853e                	mv	a0,a5
80005116:	50b2                	lw	ra,44(sp)
80005118:	6145                	addi	sp,sp,48
8000511a:	8082                	ret

Disassembly of section .text.uart_send_byte:

8000511c <uart_send_byte>:

    return status_success;
}

hpm_stat_t uart_send_byte(UART_Type *ptr, uint8_t c)
{
8000511c:	1101                	addi	sp,sp,-32
8000511e:	c62a                	sw	a0,12(sp)
80005120:	87ae                	mv	a5,a1
80005122:	00f105a3          	sb	a5,11(sp)
    uint32_t retry = 0;
80005126:	ce02                	sw	zero,28(sp)

    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80005128:	a811                	j	8000513c <.L52>

8000512a <.L55>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
8000512a:	4772                	lw	a4,28(sp)
8000512c:	6785                	lui	a5,0x1
8000512e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80005132:	00e7eb63          	bltu	a5,a4,80005148 <.L58>
            break;
        }
        retry++;
80005136:	47f2                	lw	a5,28(sp)
80005138:	0785                	addi	a5,a5,1
8000513a:	ce3e                	sw	a5,28(sp)

8000513c <.L52>:
    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
8000513c:	47b2                	lw	a5,12(sp)
8000513e:	5bdc                	lw	a5,52(a5)
80005140:	0207f793          	andi	a5,a5,32
80005144:	d3fd                	beqz	a5,8000512a <.L55>
80005146:	a011                	j	8000514a <.L54>

80005148 <.L58>:
            break;
80005148:	0001                	nop

8000514a <.L54>:
    }

    if (retry > HPM_UART_DRV_RETRY_COUNT) {
8000514a:	4772                	lw	a4,28(sp)
8000514c:	6785                	lui	a5,0x1
8000514e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80005152:	00e7f463          	bgeu	a5,a4,8000515a <.L56>
        return status_timeout;
80005156:	478d                	li	a5,3
80005158:	a031                	j	80005164 <.L57>

8000515a <.L56>:
    }

    ptr->THR = UART_THR_THR_SET(c);
8000515a:	00b14703          	lbu	a4,11(sp)
8000515e:	47b2                	lw	a5,12(sp)
80005160:	d398                	sw	a4,32(a5)
    return status_success;
80005162:	4781                	li	a5,0

80005164 <.L57>:
}
80005164:	853e                	mv	a0,a5
80005166:	6105                	addi	sp,sp,32
80005168:	8082                	ret

Disassembly of section .text.uart_init_txline_idle_detection:

8000516a <uart_init_txline_idle_detection>:
}
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
hpm_stat_t uart_init_txline_idle_detection(UART_Type *ptr, uart_rxline_idle_config_t txidle_config)
{
8000516a:	1101                	addi	sp,sp,-32
8000516c:	ce06                	sw	ra,28(sp)
8000516e:	c62a                	sw	a0,12(sp)
80005170:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_TX_IDLE_EN_MASK
80005172:	47b2                	lw	a5,12(sp)
80005174:	43d8                	lw	a4,4(a5)
80005176:	fc0107b7          	lui	a5,0xfc010
8000517a:	17fd                	addi	a5,a5,-1 # fc00ffff <__AHB_SRAM_segment_end__+0xbe07fff>
8000517c:	8f7d                	and	a4,a4,a5
8000517e:	47b2                	lw	a5,12(sp)
80005180:	c3d8                	sw	a4,4(a5)
                    | UART_IDLE_CFG_TX_IDLE_THR_MASK
                    | UART_IDLE_CFG_TX_IDLE_COND_MASK);
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80005182:	47b2                	lw	a5,12(sp)
80005184:	43d8                	lw	a4,4(a5)
80005186:	00814783          	lbu	a5,8(sp)
8000518a:	01879693          	slli	a3,a5,0x18
8000518e:	010007b7          	lui	a5,0x1000
80005192:	8efd                	and	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_THR_SET(txidle_config.threshold)
80005194:	00b14783          	lbu	a5,11(sp)
80005198:	01079613          	slli	a2,a5,0x10
8000519c:	00ff07b7          	lui	a5,0xff0
800051a0:	8ff1                	and	a5,a5,a2
800051a2:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_COND_SET(txidle_config.idle_cond);
800051a4:	00a14783          	lbu	a5,10(sp)
800051a8:	01979613          	slli	a2,a5,0x19
800051ac:	020007b7          	lui	a5,0x2000
800051b0:	8ff1                	and	a5,a5,a2
800051b2:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
800051b4:	8f5d                	or	a4,a4,a5
800051b6:	47b2                	lw	a5,12(sp)
800051b8:	c3d8                	sw	a4,4(a5)

    if (txidle_config.detect_irq_enable) {
800051ba:	00914783          	lbu	a5,9(sp)
800051be:	c799                	beqz	a5,800051cc <.L97>
        uart_enable_irq(ptr, uart_intr_tx_line_idle);
800051c0:	400005b7          	lui	a1,0x40000
800051c4:	4532                	lw	a0,12(sp)
800051c6:	1bc030ef          	jal	80008382 <uart_enable_irq>
800051ca:	a031                	j	800051d6 <.L98>

800051cc <.L97>:
    } else {
        uart_disable_irq(ptr, uart_intr_tx_line_idle);
800051cc:	400005b7          	lui	a1,0x40000
800051d0:	4532                	lw	a0,12(sp)
800051d2:	194030ef          	jal	80008366 <uart_disable_irq>

800051d6 <.L98>:
    }

    return status_success;
800051d6:	4781                	li	a5,0
}
800051d8:	853e                	mv	a0,a5
800051da:	40f2                	lw	ra,28(sp)
800051dc:	6105                	addi	sp,sp,32
800051de:	8082                	ret

Disassembly of section .text.read_pmp_cfg:

800051e0 <read_pmp_cfg>:

#define PMP_ENTRY_MAX 16
#define PMA_ENTRY_MAX 16

uint32_t read_pmp_cfg(uint32_t idx)
{
800051e0:	7179                	addi	sp,sp,-48
800051e2:	c62a                	sw	a0,12(sp)
    uint32_t pmp_cfg = 0;
800051e4:	d602                	sw	zero,44(sp)
    switch (idx) {
800051e6:	4732                	lw	a4,12(sp)
800051e8:	478d                	li	a5,3
800051ea:	04f70763          	beq	a4,a5,80005238 <.L2>
800051ee:	4732                	lw	a4,12(sp)
800051f0:	478d                	li	a5,3
800051f2:	04e7e963          	bltu	a5,a4,80005244 <.L9>
800051f6:	4732                	lw	a4,12(sp)
800051f8:	4789                	li	a5,2
800051fa:	02f70963          	beq	a4,a5,8000522c <.L4>
800051fe:	4732                	lw	a4,12(sp)
80005200:	4789                	li	a5,2
80005202:	04e7e163          	bltu	a5,a4,80005244 <.L9>
80005206:	47b2                	lw	a5,12(sp)
80005208:	c791                	beqz	a5,80005214 <.L5>
8000520a:	4732                	lw	a4,12(sp)
8000520c:	4785                	li	a5,1
8000520e:	00f70963          	beq	a4,a5,80005220 <.L6>
    case 3:
        pmp_cfg = read_csr(CSR_PMPCFG3);
        break;
    default:
        /* Do nothing */
        break;
80005212:	a80d                	j	80005244 <.L9>

80005214 <.L5>:
        pmp_cfg = read_csr(CSR_PMPCFG0);
80005214:	3a0027f3          	csrr	a5,pmpcfg0
80005218:	ce3e                	sw	a5,28(sp)
8000521a:	47f2                	lw	a5,28(sp)

8000521c <.LBE2>:
8000521c:	d63e                	sw	a5,44(sp)
        break;
8000521e:	a025                	j	80005246 <.L7>

80005220 <.L6>:
        pmp_cfg = read_csr(CSR_PMPCFG1);
80005220:	3a1027f3          	csrr	a5,pmpcfg1
80005224:	d03e                	sw	a5,32(sp)
80005226:	5782                	lw	a5,32(sp)

80005228 <.LBE3>:
80005228:	d63e                	sw	a5,44(sp)
        break;
8000522a:	a831                	j	80005246 <.L7>

8000522c <.L4>:
        pmp_cfg = read_csr(CSR_PMPCFG2);
8000522c:	3a2027f3          	csrr	a5,pmpcfg2
80005230:	d23e                	sw	a5,36(sp)
80005232:	5792                	lw	a5,36(sp)

80005234 <.LBE4>:
80005234:	d63e                	sw	a5,44(sp)
        break;
80005236:	a801                	j	80005246 <.L7>

80005238 <.L2>:
        pmp_cfg = read_csr(CSR_PMPCFG3);
80005238:	3a3027f3          	csrr	a5,pmpcfg3
8000523c:	d43e                	sw	a5,40(sp)
8000523e:	57a2                	lw	a5,40(sp)

80005240 <.LBE5>:
80005240:	d63e                	sw	a5,44(sp)
        break;
80005242:	a011                	j	80005246 <.L7>

80005244 <.L9>:
        break;
80005244:	0001                	nop

80005246 <.L7>:
    }
    return pmp_cfg;
80005246:	57b2                	lw	a5,44(sp)
}
80005248:	853e                	mv	a0,a5
8000524a:	6145                	addi	sp,sp,48
8000524c:	8082                	ret

Disassembly of section .text.write_pmp_addr:

8000524e <write_pmp_addr>:
        break;
    }
}

void write_pmp_addr(uint32_t value, uint32_t idx)
{
8000524e:	1141                	addi	sp,sp,-16
80005250:	c62a                	sw	a0,12(sp)
80005252:	c42e                	sw	a1,8(sp)
    switch (idx) {
80005254:	4722                	lw	a4,8(sp)
80005256:	47bd                	li	a5,15
80005258:	08e7ea63          	bltu	a5,a4,800052ec <.L38>
8000525c:	47a2                	lw	a5,8(sp)
8000525e:	00279713          	slli	a4,a5,0x2
80005262:	a3818793          	addi	a5,gp,-1480 # 800032d0 <.L21>
80005266:	97ba                	add	a5,a5,a4
80005268:	439c                	lw	a5,0(a5)
8000526a:	8782                	jr	a5

8000526c <.L36>:
    case 0:
        write_csr(CSR_PMPADDR0, value);
8000526c:	47b2                	lw	a5,12(sp)
8000526e:	3b079073          	csrw	pmpaddr0,a5
        break;
80005272:	a8b5                	j	800052ee <.L37>

80005274 <.L35>:
    case 1:
        write_csr(CSR_PMPADDR1, value);
80005274:	47b2                	lw	a5,12(sp)
80005276:	3b179073          	csrw	pmpaddr1,a5
        break;
8000527a:	a895                	j	800052ee <.L37>

8000527c <.L34>:
    case 2:
        write_csr(CSR_PMPADDR2, value);
8000527c:	47b2                	lw	a5,12(sp)
8000527e:	3b279073          	csrw	pmpaddr2,a5
        break;
80005282:	a0b5                	j	800052ee <.L37>

80005284 <.L33>:
    case 3:
        write_csr(CSR_PMPADDR3, value);
80005284:	47b2                	lw	a5,12(sp)
80005286:	3b379073          	csrw	pmpaddr3,a5
        break;
8000528a:	a095                	j	800052ee <.L37>

8000528c <.L32>:
    case 4:
        write_csr(CSR_PMPADDR4, value);
8000528c:	47b2                	lw	a5,12(sp)
8000528e:	3b479073          	csrw	pmpaddr4,a5
        break;
80005292:	a8b1                	j	800052ee <.L37>

80005294 <.L31>:
    case 5:
        write_csr(CSR_PMPADDR5, value);
80005294:	47b2                	lw	a5,12(sp)
80005296:	3b579073          	csrw	pmpaddr5,a5
        break;
8000529a:	a891                	j	800052ee <.L37>

8000529c <.L30>:
    case 6:
        write_csr(CSR_PMPADDR6, value);
8000529c:	47b2                	lw	a5,12(sp)
8000529e:	3b679073          	csrw	pmpaddr6,a5
        break;
800052a2:	a0b1                	j	800052ee <.L37>

800052a4 <.L29>:
    case 7:
        write_csr(CSR_PMPADDR7, value);
800052a4:	47b2                	lw	a5,12(sp)
800052a6:	3b779073          	csrw	pmpaddr7,a5
        break;
800052aa:	a091                	j	800052ee <.L37>

800052ac <.L28>:
    case 8:
        write_csr(CSR_PMPADDR8, value);
800052ac:	47b2                	lw	a5,12(sp)
800052ae:	3b879073          	csrw	pmpaddr8,a5
        break;
800052b2:	a835                	j	800052ee <.L37>

800052b4 <.L27>:
    case 9:
        write_csr(CSR_PMPADDR9, value);
800052b4:	47b2                	lw	a5,12(sp)
800052b6:	3b979073          	csrw	pmpaddr9,a5
        break;
800052ba:	a815                	j	800052ee <.L37>

800052bc <.L26>:
    case 10:
        write_csr(CSR_PMPADDR10, value);
800052bc:	47b2                	lw	a5,12(sp)
800052be:	3ba79073          	csrw	pmpaddr10,a5
        break;
800052c2:	a035                	j	800052ee <.L37>

800052c4 <.L25>:
    case 11:
        write_csr(CSR_PMPADDR11, value);
800052c4:	47b2                	lw	a5,12(sp)
800052c6:	3bb79073          	csrw	pmpaddr11,a5
        break;
800052ca:	a015                	j	800052ee <.L37>

800052cc <.L24>:
    case 12:
        write_csr(CSR_PMPADDR12, value);
800052cc:	47b2                	lw	a5,12(sp)
800052ce:	3bc79073          	csrw	pmpaddr12,a5
        break;
800052d2:	a831                	j	800052ee <.L37>

800052d4 <.L23>:
    case 13:
        write_csr(CSR_PMPADDR13, value);
800052d4:	47b2                	lw	a5,12(sp)
800052d6:	3bd79073          	csrw	pmpaddr13,a5
        break;
800052da:	a811                	j	800052ee <.L37>

800052dc <.L22>:
    case 14:
        write_csr(CSR_PMPADDR14, value);
800052dc:	47b2                	lw	a5,12(sp)
800052de:	3be79073          	csrw	pmpaddr14,a5
        break;
800052e2:	a031                	j	800052ee <.L37>

800052e4 <.L20>:
    case 15:
        write_csr(CSR_PMPADDR15, value);
800052e4:	47b2                	lw	a5,12(sp)
800052e6:	3bf79073          	csrw	pmpaddr15,a5
        break;
800052ea:	a011                	j	800052ee <.L37>

800052ec <.L38>:
    default:
        /* Do nothing */
        break;
800052ec:	0001                	nop

800052ee <.L37>:
    }
}
800052ee:	0001                	nop
800052f0:	0141                	addi	sp,sp,16
800052f2:	8082                	ret

Disassembly of section .text.read_pma_cfg:

800052f4 <read_pma_cfg>:
    return status_success;
}

#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
uint32_t read_pma_cfg(uint32_t idx)
{
800052f4:	7179                	addi	sp,sp,-48
800052f6:	c62a                	sw	a0,12(sp)
    uint32_t pma_cfg = 0;
800052f8:	d602                	sw	zero,44(sp)
    switch (idx) {
800052fa:	4732                	lw	a4,12(sp)
800052fc:	478d                	li	a5,3
800052fe:	04f70763          	beq	a4,a5,8000534c <.L73>
80005302:	4732                	lw	a4,12(sp)
80005304:	478d                	li	a5,3
80005306:	04e7e963          	bltu	a5,a4,80005358 <.L80>
8000530a:	4732                	lw	a4,12(sp)
8000530c:	4789                	li	a5,2
8000530e:	02f70963          	beq	a4,a5,80005340 <.L75>
80005312:	4732                	lw	a4,12(sp)
80005314:	4789                	li	a5,2
80005316:	04e7e163          	bltu	a5,a4,80005358 <.L80>
8000531a:	47b2                	lw	a5,12(sp)
8000531c:	c791                	beqz	a5,80005328 <.L76>
8000531e:	4732                	lw	a4,12(sp)
80005320:	4785                	li	a5,1
80005322:	00f70963          	beq	a4,a5,80005334 <.L77>
    case 3:
        pma_cfg = read_csr(CSR_PMACFG3);
        break;
    default:
        /* Do nothing */
        break;
80005326:	a80d                	j	80005358 <.L80>

80005328 <.L76>:
        pma_cfg = read_csr(CSR_PMACFG0);
80005328:	bc0027f3          	csrr	a5,0xbc0
8000532c:	ce3e                	sw	a5,28(sp)
8000532e:	47f2                	lw	a5,28(sp)

80005330 <.LBE24>:
80005330:	d63e                	sw	a5,44(sp)
        break;
80005332:	a025                	j	8000535a <.L78>

80005334 <.L77>:
        pma_cfg = read_csr(CSR_PMACFG1);
80005334:	bc1027f3          	csrr	a5,0xbc1
80005338:	d03e                	sw	a5,32(sp)
8000533a:	5782                	lw	a5,32(sp)

8000533c <.LBE25>:
8000533c:	d63e                	sw	a5,44(sp)
        break;
8000533e:	a831                	j	8000535a <.L78>

80005340 <.L75>:
        pma_cfg = read_csr(CSR_PMACFG2);
80005340:	bc2027f3          	csrr	a5,0xbc2
80005344:	d23e                	sw	a5,36(sp)
80005346:	5792                	lw	a5,36(sp)

80005348 <.LBE26>:
80005348:	d63e                	sw	a5,44(sp)
        break;
8000534a:	a801                	j	8000535a <.L78>

8000534c <.L73>:
        pma_cfg = read_csr(CSR_PMACFG3);
8000534c:	bc3027f3          	csrr	a5,0xbc3
80005350:	d43e                	sw	a5,40(sp)
80005352:	57a2                	lw	a5,40(sp)

80005354 <.LBE27>:
80005354:	d63e                	sw	a5,44(sp)
        break;
80005356:	a011                	j	8000535a <.L78>

80005358 <.L80>:
        break;
80005358:	0001                	nop

8000535a <.L78>:
    }
    return pma_cfg;
8000535a:	57b2                	lw	a5,44(sp)
}
8000535c:	853e                	mv	a0,a5
8000535e:	6145                	addi	sp,sp,48
80005360:	8082                	ret

Disassembly of section .text.write_pma_addr:

80005362 <write_pma_addr>:
        /* Do nothing */
        break;
    }
}
void write_pma_addr(uint32_t value, uint32_t idx)
{
80005362:	1141                	addi	sp,sp,-16
80005364:	c62a                	sw	a0,12(sp)
80005366:	c42e                	sw	a1,8(sp)
    switch (idx) {
80005368:	4722                	lw	a4,8(sp)
8000536a:	47bd                	li	a5,15
8000536c:	08e7ea63          	bltu	a5,a4,80005400 <.L109>
80005370:	47a2                	lw	a5,8(sp)
80005372:	00279713          	slli	a4,a5,0x2
80005376:	a7818793          	addi	a5,gp,-1416 # 80003310 <.L92>
8000537a:	97ba                	add	a5,a5,a4
8000537c:	439c                	lw	a5,0(a5)
8000537e:	8782                	jr	a5

80005380 <.L107>:
    case 0:
        write_csr(CSR_PMAADDR0, value);
80005380:	47b2                	lw	a5,12(sp)
80005382:	bd079073          	csrw	0xbd0,a5
        break;
80005386:	a8b5                	j	80005402 <.L108>

80005388 <.L106>:
    case 1:
        write_csr(CSR_PMAADDR1, value);
80005388:	47b2                	lw	a5,12(sp)
8000538a:	bd179073          	csrw	0xbd1,a5
        break;
8000538e:	a895                	j	80005402 <.L108>

80005390 <.L105>:
    case 2:
        write_csr(CSR_PMAADDR2, value);
80005390:	47b2                	lw	a5,12(sp)
80005392:	bd279073          	csrw	0xbd2,a5
        break;
80005396:	a0b5                	j	80005402 <.L108>

80005398 <.L104>:
    case 3:
        write_csr(CSR_PMAADDR3, value);
80005398:	47b2                	lw	a5,12(sp)
8000539a:	bd379073          	csrw	0xbd3,a5
        break;
8000539e:	a095                	j	80005402 <.L108>

800053a0 <.L103>:
    case 4:
        write_csr(CSR_PMAADDR4, value);
800053a0:	47b2                	lw	a5,12(sp)
800053a2:	bd479073          	csrw	0xbd4,a5
        break;
800053a6:	a8b1                	j	80005402 <.L108>

800053a8 <.L102>:
    case 5:
        write_csr(CSR_PMAADDR5, value);
800053a8:	47b2                	lw	a5,12(sp)
800053aa:	bd579073          	csrw	0xbd5,a5
        break;
800053ae:	a891                	j	80005402 <.L108>

800053b0 <.L101>:
    case 6:
        write_csr(CSR_PMAADDR6, value);
800053b0:	47b2                	lw	a5,12(sp)
800053b2:	bd679073          	csrw	0xbd6,a5
        break;
800053b6:	a0b1                	j	80005402 <.L108>

800053b8 <.L100>:
    case 7:
        write_csr(CSR_PMAADDR7, value);
800053b8:	47b2                	lw	a5,12(sp)
800053ba:	bd779073          	csrw	0xbd7,a5
        break;
800053be:	a091                	j	80005402 <.L108>

800053c0 <.L99>:
    case 8:
        write_csr(CSR_PMAADDR8, value);
800053c0:	47b2                	lw	a5,12(sp)
800053c2:	bd879073          	csrw	0xbd8,a5
        break;
800053c6:	a835                	j	80005402 <.L108>

800053c8 <.L98>:
    case 9:
        write_csr(CSR_PMAADDR9, value);
800053c8:	47b2                	lw	a5,12(sp)
800053ca:	bd979073          	csrw	0xbd9,a5
        break;
800053ce:	a815                	j	80005402 <.L108>

800053d0 <.L97>:
    case 10:
        write_csr(CSR_PMAADDR10, value);
800053d0:	47b2                	lw	a5,12(sp)
800053d2:	bda79073          	csrw	0xbda,a5
        break;
800053d6:	a035                	j	80005402 <.L108>

800053d8 <.L96>:
    case 11:
        write_csr(CSR_PMAADDR11, value);
800053d8:	47b2                	lw	a5,12(sp)
800053da:	bdb79073          	csrw	0xbdb,a5
        break;
800053de:	a015                	j	80005402 <.L108>

800053e0 <.L95>:
    case 12:
        write_csr(CSR_PMAADDR12, value);
800053e0:	47b2                	lw	a5,12(sp)
800053e2:	bdc79073          	csrw	0xbdc,a5
        break;
800053e6:	a831                	j	80005402 <.L108>

800053e8 <.L94>:
    case 13:
        write_csr(CSR_PMAADDR13, value);
800053e8:	47b2                	lw	a5,12(sp)
800053ea:	bdd79073          	csrw	0xbdd,a5
        break;
800053ee:	a811                	j	80005402 <.L108>

800053f0 <.L93>:
    case 14:
        write_csr(CSR_PMAADDR14, value);
800053f0:	47b2                	lw	a5,12(sp)
800053f2:	bde79073          	csrw	0xbde,a5
        break;
800053f6:	a031                	j	80005402 <.L108>

800053f8 <.L91>:
    case 15:
        write_csr(CSR_PMAADDR15, value);
800053f8:	47b2                	lw	a5,12(sp)
800053fa:	bdf79073          	csrw	0xbdf,a5
        break;
800053fe:	a011                	j	80005402 <.L108>

80005400 <.L109>:
    default:
        /* Do nothing */
        break;
80005400:	0001                	nop

80005402 <.L108>:
    }
}
80005402:	0001                	nop
80005404:	0141                	addi	sp,sp,16
80005406:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80005408 <pwmv2_shadow_register_unlock>:
{
80005408:	1141                	addi	sp,sp,-16
8000540a:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
8000540c:	47b2                	lw	a5,12(sp)
8000540e:	b0382737          	lui	a4,0xb0382
80005412:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80005416:	c398                	sw	a4,0(a5)
}
80005418:	0001                	nop
8000541a:	0141                	addi	sp,sp,16
8000541c:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_trigmux:

8000541e <pwmv2_select_cmp_trigmux>:
{
8000541e:	1141                	addi	sp,sp,-16
80005420:	c62a                	sw	a0,12(sp)
80005422:	87ae                	mv	a5,a1
80005424:	8732                	mv	a4,a2
80005426:	00f105a3          	sb	a5,11(sp)
8000542a:	87ba                	mv	a5,a4
8000542c:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_TRIG_SEL_MASK) | PWMV2_CMP_CFG_CMP_TRIG_SEL_SET(trig_index);
80005430:	00b14783          	lbu	a5,11(sp)
80005434:	4732                	lw	a4,12(sp)
80005436:	08078793          	addi	a5,a5,128 # 2000080 <_extram_size+0x80>
8000543a:	0792                	slli	a5,a5,0x4
8000543c:	97ba                	add	a5,a5,a4
8000543e:	4398                	lw	a4,0(a5)
80005440:	900007b7          	lui	a5,0x90000
80005444:	17fd                	addi	a5,a5,-1 # 8fffffff <__FLASH_segment_end__+0xeffffff>
80005446:	00f776b3          	and	a3,a4,a5
8000544a:	00a14783          	lbu	a5,10(sp)
8000544e:	01c79713          	slli	a4,a5,0x1c
80005452:	700007b7          	lui	a5,0x70000
80005456:	8f7d                	and	a4,a4,a5
80005458:	00b14783          	lbu	a5,11(sp)
8000545c:	8f55                	or	a4,a4,a3
8000545e:	46b2                	lw	a3,12(sp)
80005460:	08078793          	addi	a5,a5,128 # 70000080 <_extram_size+0x6e000080>
80005464:	0792                	slli	a5,a5,0x4
80005466:	97b6                	add	a5,a5,a3
80005468:	c398                	sw	a4,0(a5)
}
8000546a:	0001                	nop
8000546c:	0141                	addi	sp,sp,16
8000546e:	8082                	ret

Disassembly of section .text.pwmv2_cmp_update_trig_time:

80005470 <pwmv2_cmp_update_trig_time>:
{
80005470:	1141                	addi	sp,sp,-16
80005472:	c62a                	sw	a0,12(sp)
80005474:	87ae                	mv	a5,a1
80005476:	8732                	mv	a4,a2
80005478:	00f105a3          	sb	a5,11(sp)
8000547c:	87ba                	mv	a5,a4
8000547e:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_UPDATE_TIME_MASK) | PWMV2_CMP_CFG_CMP_UPDATE_TIME_SET(trig_time);
80005482:	00b14783          	lbu	a5,11(sp)
80005486:	4732                	lw	a4,12(sp)
80005488:	08078793          	addi	a5,a5,128
8000548c:	0792                	slli	a5,a5,0x4
8000548e:	97ba                	add	a5,a5,a4
80005490:	4398                	lw	a4,0(a5)
80005492:	f90007b7          	lui	a5,0xf9000
80005496:	17fd                	addi	a5,a5,-1 # f8ffffff <__AHB_SRAM_segment_end__+0x8df7fff>
80005498:	00f776b3          	and	a3,a4,a5
8000549c:	00a14783          	lbu	a5,10(sp)
800054a0:	01879713          	slli	a4,a5,0x18
800054a4:	070007b7          	lui	a5,0x7000
800054a8:	8f7d                	and	a4,a4,a5
800054aa:	00b14783          	lbu	a5,11(sp)
800054ae:	8f55                	or	a4,a4,a3
800054b0:	46b2                	lw	a3,12(sp)
800054b2:	08078793          	addi	a5,a5,128 # 7000080 <_extram_size+0x5000080>
800054b6:	0792                	slli	a5,a5,0x4
800054b8:	97b6                	add	a5,a5,a3
800054ba:	c398                	sw	a4,0(a5)
}
800054bc:	0001                	nop
800054be:	0141                	addi	sp,sp,16
800054c0:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

800054c2 <pwmv2_select_cmp_source>:
{
800054c2:	1141                	addi	sp,sp,-16
800054c4:	c62a                	sw	a0,12(sp)
800054c6:	87ae                	mv	a5,a1
800054c8:	8736                	mv	a4,a3
800054ca:	00f105a3          	sb	a5,11(sp)
800054ce:	87b2                	mv	a5,a2
800054d0:	00f10523          	sb	a5,10(sp)
800054d4:	87ba                	mv	a5,a4
800054d6:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
800054da:	00b14783          	lbu	a5,11(sp)
800054de:	4732                	lw	a4,12(sp)
800054e0:	08078793          	addi	a5,a5,128
800054e4:	0792                	slli	a5,a5,0x4
800054e6:	97ba                	add	a5,a5,a4
800054e8:	4398                	lw	a4,0(a5)
800054ea:	ffc107b7          	lui	a5,0xffc10
800054ee:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
800054f0:	00f776b3          	and	a3,a4,a5
800054f4:	00a14703          	lbu	a4,10(sp)
800054f8:	00914783          	lbu	a5,9(sp)
800054fc:	97ba                	add	a5,a5,a4
800054fe:	01079713          	slli	a4,a5,0x10
80005502:	003f07b7          	lui	a5,0x3f0
80005506:	8f7d                	and	a4,a4,a5
80005508:	00b14783          	lbu	a5,11(sp)
8000550c:	8f55                	or	a4,a4,a3
8000550e:	46b2                	lw	a3,12(sp)
80005510:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80005514:	0792                	slli	a5,a5,0x4
80005516:	97b6                	add	a5,a5,a3
80005518:	c398                	sw	a4,0(a5)
}
8000551a:	0001                	nop
8000551c:	0141                	addi	sp,sp,16
8000551e:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80005520 <pwmv2_cmp_select_counter>:
{
80005520:	1141                	addi	sp,sp,-16
80005522:	c62a                	sw	a0,12(sp)
80005524:	87ae                	mv	a5,a1
80005526:	8732                	mv	a4,a2
80005528:	00f105a3          	sb	a5,11(sp)
8000552c:	87ba                	mv	a5,a4
8000552e:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80005532:	00b14703          	lbu	a4,11(sp)
80005536:	47bd                	li	a5,15
80005538:	02e7fc63          	bgeu	a5,a4,80005570 <.L10>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
8000553c:	00b14783          	lbu	a5,11(sp)
80005540:	4732                	lw	a4,12(sp)
80005542:	08078793          	addi	a5,a5,128
80005546:	0792                	slli	a5,a5,0x4
80005548:	97ba                	add	a5,a5,a4
8000554a:	4398                	lw	a4,0(a5)
8000554c:	77d1                	lui	a5,0xffff4
8000554e:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80005550:	00f776b3          	and	a3,a4,a5
80005554:	00a14783          	lbu	a5,10(sp)
80005558:	07ba                	slli	a5,a5,0xe
8000555a:	0807c733          	zext.h	a4,a5
8000555e:	00b14783          	lbu	a5,11(sp)
80005562:	8f55                	or	a4,a4,a3
80005564:	46b2                	lw	a3,12(sp)
80005566:	08078793          	addi	a5,a5,128
8000556a:	0792                	slli	a5,a5,0x4
8000556c:	97b6                	add	a5,a5,a3
8000556e:	c398                	sw	a4,0(a5)

80005570 <.L10>:
}
80005570:	0001                	nop
80005572:	0141                	addi	sp,sp,16
80005574:	8082                	ret

Disassembly of section .text.pwmv2_config_async_fault_source:

80005576 <pwmv2_config_async_fault_source>:
        pwmv2_shadow_register_lock(pwm_x);
    }
}

void pwmv2_config_async_fault_source(PWMV2_Type *pwm_x, pwm_channel_t index, pwmv2_async_fault_source_config_t *config)
{
80005576:	1141                	addi	sp,sp,-16
80005578:	c62a                	sw	a0,12(sp)
8000557a:	87ae                	mv	a5,a1
8000557c:	c232                	sw	a2,4(sp)
8000557e:	00f105a3          	sb	a5,11(sp)
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80005582:	00b14783          	lbu	a5,11(sp)
80005586:	4732                	lw	a4,12(sp)
80005588:	07c1                	addi	a5,a5,16
8000558a:	0792                	slli	a5,a5,0x4
8000558c:	97ba                	add	a5,a5,a4
8000558e:	4398                	lw	a4,0(a5)
80005590:	77fd                	lui	a5,0xfffff
80005592:	0bf78793          	addi	a5,a5,191 # fffff0bf <__AHB_SRAM_segment_end__+0xfdf70bf>
80005596:	8f7d                	and	a4,a4,a5
        | PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_SET(config->async_signal_from_pad_index)
80005598:	4792                	lw	a5,4(sp)
8000559a:	0007c783          	lbu	a5,0(a5)
8000559e:	00879693          	slli	a3,a5,0x8
800055a2:	6785                	lui	a5,0x1
800055a4:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
800055a8:	8ff5                	and	a5,a5,a3
800055aa:	00f766b3          	or	a3,a4,a5
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
800055ae:	4792                	lw	a5,4(sp)
800055b0:	0017c783          	lbu	a5,1(a5)
800055b4:	079a                	slli	a5,a5,0x6
800055b6:	0407f713          	andi	a4,a5,64
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
800055ba:	00b14783          	lbu	a5,11(sp)
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
800055be:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
800055c0:	46b2                	lw	a3,12(sp)
800055c2:	07c1                	addi	a5,a5,16
800055c4:	0792                	slli	a5,a5,0x4
800055c6:	97b6                	add	a5,a5,a3
800055c8:	c398                	sw	a4,0(a5)
}
800055ca:	0001                	nop
800055cc:	0141                	addi	sp,sp,16
800055ce:	8082                	ret

Disassembly of section .text.pwmv2_config_pwm:

800055d0 <pwmv2_config_pwm>:

void pwmv2_config_pwm(PWMV2_Type *pwm_x, pwm_channel_t index,
                                  pwmv2_config_t *config, bool enable_pair_mode)
{
800055d0:	1101                	addi	sp,sp,-32
800055d2:	ce06                	sw	ra,28(sp)
800055d4:	c62a                	sw	a0,12(sp)
800055d6:	87ae                	mv	a5,a1
800055d8:	c232                	sw	a2,4(sp)
800055da:	8736                	mv	a4,a3
800055dc:	00f105a3          	sb	a5,11(sp)
800055e0:	87ba                	mv	a5,a4
800055e2:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800055e6:	4792                	lw	a5,4(sp)
800055e8:	0047c783          	lbu	a5,4(a5)
800055ec:	01879713          	slli	a4,a5,0x18
800055f0:	010007b7          	lui	a5,0x1000
800055f4:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800055f6:	4792                	lw	a5,4(sp)
800055f8:	0037c783          	lbu	a5,3(a5) # 1000003 <_flash_size+0x3>
800055fc:	0786                	slli	a5,a5,0x1
800055fe:	8b89                	andi	a5,a5,2
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005600:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
80005602:	4792                	lw	a5,4(sp)
80005604:	0017c783          	lbu	a5,1(a5)
80005608:	0796                	slli	a5,a5,0x5
8000560a:	0207f793          	andi	a5,a5,32
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
8000560e:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
80005610:	4792                	lw	a5,4(sp)
80005612:	0027c783          	lbu	a5,2(a5)
80005616:	0792                	slli	a5,a5,0x4
80005618:	8bc1                	andi	a5,a5,16
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
8000561a:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
8000561c:	4792                	lw	a5,4(sp)
8000561e:	0087c783          	lbu	a5,8(a5)
80005622:	078a                	slli	a5,a5,0x2
80005624:	8b91                	andi	a5,a5,4
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
80005626:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POLARITY_OPT0_SET(config->enable_polarity_shadow);
80005628:	4792                	lw	a5,4(sp)
8000562a:	0057c783          	lbu	a5,5(a5)
8000562e:	86be                	mv	a3,a5
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005630:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80005634:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005636:	46b2                	lw	a3,12(sp)
80005638:	07c1                	addi	a5,a5,16
8000563a:	0792                	slli	a5,a5,0x4
8000563c:	97b6                	add	a5,a5,a3
8000563e:	c398                	sw	a4,0(a5)
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005640:	4792                	lw	a5,4(sp)
80005642:	0007c783          	lbu	a5,0(a5)
80005646:	01c79713          	slli	a4,a5,0x1c
8000564a:	100007b7          	lui	a5,0x10000
8000564e:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005650:	4792                	lw	a5,4(sp)
80005652:	00f7c783          	lbu	a5,15(a5) # 1000000f <_extram_size+0xe00000f>
80005656:	01a79693          	slli	a3,a5,0x1a
8000565a:	0c0007b7          	lui	a5,0xc000
8000565e:	8ff5                	and	a5,a5,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005660:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005662:	4792                	lw	a5,4(sp)
80005664:	00b7c783          	lbu	a5,11(a5) # c00000b <_extram_size+0xa00000b>
80005668:	01879693          	slli	a3,a5,0x18
8000566c:	030007b7          	lui	a5,0x3000
80005670:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005672:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005674:	4792                	lw	a5,4(sp)
80005676:	00c7c783          	lbu	a5,12(a5) # 300000c <_extram_size+0x100000c>
8000567a:	01679693          	slli	a3,a5,0x16
8000567e:	00c007b7          	lui	a5,0xc00
80005682:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005684:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
80005686:	00a14783          	lbu	a5,10(sp)
8000568a:	01479693          	slli	a3,a5,0x14
8000568e:	001007b7          	lui	a5,0x100
80005692:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005694:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
80005696:	4792                	lw	a5,4(sp)
80005698:	0097c783          	lbu	a5,9(a5) # 100009 <__AXI_SRAM_segment_size__+0x80009>
8000569c:	01279693          	slli	a3,a5,0x12
800056a0:	000c07b7          	lui	a5,0xc0
800056a4:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
800056a6:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
800056a8:	4792                	lw	a5,4(sp)
800056aa:	0117c783          	lbu	a5,17(a5) # c0011 <__AXI_SRAM_segment_size__+0x40011>
800056ae:	01079693          	slli	a3,a5,0x10
800056b2:	000307b7          	lui	a5,0x30
800056b6:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
800056b8:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
800056ba:	4792                	lw	a5,4(sp)
800056bc:	00e7c783          	lbu	a5,14(a5) # 3000e <__FLASH_segment_used_size__+0x28006>
800056c0:	00c79693          	slli	a3,a5,0xc
800056c4:	679d                	lui	a5,0x7
800056c6:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
800056c8:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800056ca:	4792                	lw	a5,4(sp)
800056cc:	0107c783          	lbu	a5,16(a5) # 7010 <__HEAPSIZE__+0x3010>
800056d0:	07a2                	slli	a5,a5,0x8
800056d2:	7007f793          	andi	a5,a5,1792
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
800056d6:	00f766b3          	or	a3,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_SEL_SET(config->fault_recovery_trigmux_index);
800056da:	4792                	lw	a5,4(sp)
800056dc:	00d7c783          	lbu	a5,13(a5)
800056e0:	0077f713          	andi	a4,a5,7
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800056e4:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800056e8:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800056ea:	46b2                	lw	a3,12(sp)
800056ec:	07c1                	addi	a5,a5,16
800056ee:	0792                	slli	a5,a5,0x4
800056f0:	97b6                	add	a5,a5,a3
800056f2:	c3d8                	sw	a4,4(a5)
    pwmv2_config_async_fault_source(pwm_x, index, &config->async_fault_source);
800056f4:	4792                	lw	a5,4(sp)
800056f6:	00678713          	addi	a4,a5,6
800056fa:	00b14783          	lbu	a5,11(sp)
800056fe:	863a                	mv	a2,a4
80005700:	85be                	mv	a1,a5
80005702:	4532                	lw	a0,12(sp)
80005704:	3d8d                	jal	80005576 <pwmv2_config_async_fault_source>
    if (enable_pair_mode) {
80005706:	00a14783          	lbu	a5,10(sp)
8000570a:	cf99                	beqz	a5,80005728 <.L28>
        pwmv2_set_dead_area_hrpwm(pwm_x, index, (uint16_t)config->dead_zone_in_half_cycle, config->dead_zone_hrpwm);
8000570c:	4792                	lw	a5,4(sp)
8000570e:	4bdc                	lw	a5,20(a5)
80005710:	0807c733          	zext.h	a4,a5
80005714:	4792                	lw	a5,4(sp)
80005716:	0187c683          	lbu	a3,24(a5)
8000571a:	00b14783          	lbu	a5,11(sp)
8000571e:	863a                	mv	a2,a4
80005720:	85be                	mv	a1,a5
80005722:	4532                	lw	a0,12(sp)
80005724:	21a030ef          	jal	8000893e <pwmv2_set_dead_area_hrpwm>

80005728 <.L28>:
    }
}
80005728:	0001                	nop
8000572a:	40f2                	lw	ra,28(sp)
8000572c:	6105                	addi	sp,sp,32
8000572e:	8082                	ret

Disassembly of section .text.adc16_get_default_config:

80005730 <adc16_get_default_config>:
#ifndef ADC16_RETRY_TO_GET_RESULT_COUNT
#define ADC16_RETRY_TO_GET_RESULT_COUNT (100U)
#endif

void adc16_get_default_config(adc16_config_t *config)
{
80005730:	1141                	addi	sp,sp,-16
80005732:	c62a                	sw	a0,12(sp)
    config->res                = adc16_res_16_bits;
80005734:	47b2                	lw	a5,12(sp)
80005736:	4755                	li	a4,21
80005738:	00e78023          	sb	a4,0(a5)
    config->conv_mode          = adc16_conv_mode_oneshot;
8000573c:	47b2                	lw	a5,12(sp)
8000573e:	000780a3          	sb	zero,1(a5)
    config->adc_clk_div        = adc16_clock_divider_1;
80005742:	47b2                	lw	a5,12(sp)
80005744:	4705                	li	a4,1
80005746:	c3d8                	sw	a4,4(a5)
    config->wait_dis           = true;
80005748:	47b2                	lw	a5,12(sp)
8000574a:	4705                	li	a4,1
8000574c:	00e784a3          	sb	a4,9(a5)
    config->sel_sync_ahb       = true;
80005750:	47b2                	lw	a5,12(sp)
80005752:	4705                	li	a4,1
80005754:	00e78523          	sb	a4,10(a5)
    config->port3_realtime     = false;
80005758:	47b2                	lw	a5,12(sp)
8000575a:	00078423          	sb	zero,8(a5)
    config->adc_ahb_en         = false;
8000575e:	47b2                	lw	a5,12(sp)
80005760:	000785a3          	sb	zero,11(a5)
}
80005764:	0001                	nop
80005766:	0141                	addi	sp,sp,16
80005768:	8082                	ret

Disassembly of section .text.pcfg_dcdc_switch_to_dcm_mode:

8000576a <pcfg_dcdc_switch_to_dcm_mode>:
    ptr->DCDC_LPMODE = (ptr->DCDC_LPMODE & ~PCFG_DCDC_LPMODE_STBY_VOLT_MASK) | PCFG_DCDC_LPMODE_STBY_VOLT_SET(mv);
    return stat;
}

void pcfg_dcdc_switch_to_dcm_mode(PCFG_Type *ptr)
{
8000576a:	7139                	addi	sp,sp,-64
8000576c:	c62a                	sw	a0,12(sp)
    const uint8_t pcfc_dcdc_min_duty_cycle[] = {
8000576e:	ab818793          	addi	a5,gp,-1352 # 80003350 <.LC0>
80005772:	0007a883          	lw	a7,0(a5)
80005776:	0047a803          	lw	a6,4(a5)
8000577a:	4788                	lw	a0,8(a5)
8000577c:	47cc                	lw	a1,12(a5)
8000577e:	4b90                	lw	a2,16(a5)
80005780:	4bd4                	lw	a3,20(a5)
80005782:	4f98                	lw	a4,24(a5)
80005784:	4fdc                	lw	a5,28(a5)
80005786:	ce46                	sw	a7,28(sp)
80005788:	d042                	sw	a6,32(sp)
8000578a:	d22a                	sw	a0,36(sp)
8000578c:	d42e                	sw	a1,40(sp)
8000578e:	d632                	sw	a2,44(sp)
80005790:	d836                	sw	a3,48(sp)
80005792:	da3a                	sw	a4,52(sp)
80005794:	dc3e                	sw	a5,56(sp)
        0x76, 0x78, 0x78, 0x78, 0x78, 0x7A, 0x7A, 0x7A,
        0x7A, 0x7C, 0x7C, 0x7C, 0x7E, 0x7E, 0x7E, 0x7E
    };
    uint16_t voltage;

    ptr->DCDC_MODE |= 0x77000u;
80005796:	47b2                	lw	a5,12(sp)
80005798:	4b98                	lw	a4,16(a5)
8000579a:	000777b7          	lui	a5,0x77
8000579e:	8f5d                	or	a4,a4,a5
800057a0:	47b2                	lw	a5,12(sp)
800057a2:	cb98                	sw	a4,16(a5)
    ptr->DCDC_ADVMODE = (ptr->DCDC_ADVMODE & ~0x73F0067u) | 0x4120067u;
800057a4:	47b2                	lw	a5,12(sp)
800057a6:	5398                	lw	a4,32(a5)
800057a8:	f8c107b7          	lui	a5,0xf8c10
800057ac:	f9878793          	addi	a5,a5,-104 # f8c0ff98 <__AHB_SRAM_segment_end__+0x8a07f98>
800057b0:	8f7d                	and	a4,a4,a5
800057b2:	041207b7          	lui	a5,0x4120
800057b6:	06778793          	addi	a5,a5,103 # 4120067 <_extram_size+0x2120067>
800057ba:	8f5d                	or	a4,a4,a5
800057bc:	47b2                	lw	a5,12(sp)
800057be:	d398                	sw	a4,32(a5)
    ptr->DCDC_PROT &= ~PCFG_DCDC_PROT_SHORT_CURRENT_MASK;
800057c0:	47b2                	lw	a5,12(sp)
800057c2:	4f9c                	lw	a5,24(a5)
800057c4:	fef7f713          	andi	a4,a5,-17
800057c8:	47b2                	lw	a5,12(sp)
800057ca:	cf98                	sw	a4,24(a5)
    ptr->DCDC_PROT |= PCFG_DCDC_PROT_DISABLE_SHORT_MASK;
800057cc:	47b2                	lw	a5,12(sp)
800057ce:	4f9c                	lw	a5,24(a5)
800057d0:	0807e713          	ori	a4,a5,128
800057d4:	47b2                	lw	a5,12(sp)
800057d6:	cf98                	sw	a4,24(a5)
    ptr->DCDC_MISC = 0x100000u;
800057d8:	47b2                	lw	a5,12(sp)
800057da:	00100737          	lui	a4,0x100
800057de:	d798                	sw	a4,40(a5)
    voltage = PCFG_DCDC_MODE_VOLT_GET(ptr->DCDC_MODE);
800057e0:	47b2                	lw	a5,12(sp)
800057e2:	4b9c                	lw	a5,16(a5)
800057e4:	0807c733          	zext.h	a4,a5
800057e8:	6785                	lui	a5,0x1
800057ea:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
800057ec:	8ff9                	and	a5,a5,a4
800057ee:	02f11f23          	sh	a5,62(sp)
    voltage = (voltage - 600) / 25;
800057f2:	03e15783          	lhu	a5,62(sp)
800057f6:	da878793          	addi	a5,a5,-600
800057fa:	51eb8737          	lui	a4,0x51eb8
800057fe:	51f70713          	addi	a4,a4,1311 # 51eb851f <_extram_size+0x4feb851f>
80005802:	02e79733          	mulh	a4,a5,a4
80005806:	870d                	srai	a4,a4,0x3
80005808:	87fd                	srai	a5,a5,0x1f
8000580a:	40f707b3          	sub	a5,a4,a5
8000580e:	02f11f23          	sh	a5,62(sp)
    ptr->DCDC_ADVPARAM = (ptr->DCDC_ADVPARAM & ~PCFG_DCDC_ADVPARAM_MIN_DUT_MASK) | PCFG_DCDC_ADVPARAM_MIN_DUT_SET(pcfc_dcdc_min_duty_cycle[voltage]);
80005812:	47b2                	lw	a5,12(sp)
80005814:	53d8                	lw	a4,36(a5)
80005816:	77e1                	lui	a5,0xffff8
80005818:	0ff78793          	addi	a5,a5,255 # ffff80ff <__AHB_SRAM_segment_end__+0xfdf00ff>
8000581c:	8f7d                	and	a4,a4,a5
8000581e:	03e15783          	lhu	a5,62(sp)
80005822:	04078793          	addi	a5,a5,64
80005826:	978a                	add	a5,a5,sp
80005828:	fdc7c783          	lbu	a5,-36(a5)
8000582c:	00879693          	slli	a3,a5,0x8
80005830:	67a1                	lui	a5,0x8
80005832:	f0078793          	addi	a5,a5,-256 # 7f00 <__HEAPSIZE__+0x3f00>
80005836:	8ff5                	and	a5,a5,a3
80005838:	8f5d                	or	a4,a4,a5
8000583a:	47b2                	lw	a5,12(sp)
8000583c:	d3d8                	sw	a4,36(a5)
}
8000583e:	0001                	nop
80005840:	6121                	addi	sp,sp,64
80005842:	8082                	ret

Disassembly of section .text.qeiv2_config_phmax_phparam:

80005844 <qeiv2_config_phmax_phparam>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] phmax maximum phcnt number, phcnt will rollover to 0 when it upcount to (phmax-1)
 */
static inline void qeiv2_config_phmax_phparam(QEIV2_Type *qeiv2_x, uint32_t phmax)
{
80005844:	1101                	addi	sp,sp,-32
80005846:	c62a                	sw	a0,12(sp)
80005848:	c42e                	sw	a1,8(sp)
    uint32_t tmp;

    if (phmax > 0u) {
8000584a:	47a2                	lw	a5,8(sp)
8000584c:	c781                	beqz	a5,80005854 <.L3>
        phmax--;
8000584e:	47a2                	lw	a5,8(sp)
80005850:	17fd                	addi	a5,a5,-1
80005852:	c43e                	sw	a5,8(sp)

80005854 <.L3>:
    }
    qeiv2_x->PHCFG = QEIV2_PHCFG_PHMAX_SET(phmax);
80005854:	47b2                	lw	a5,12(sp)
80005856:	4722                	lw	a4,8(sp)
80005858:	c3d8                	sw	a4,4(a5)
    if (phmax == 0u) {
8000585a:	47a2                	lw	a5,8(sp)
8000585c:	e791                	bnez	a5,80005868 <.L4>
        qeiv2_x->PHASE_PARAM = 0xFFFFFFFFu;
8000585e:	47b2                	lw	a5,12(sp)
80005860:	577d                	li	a4,-1
80005862:	22e7a823          	sw	a4,560(a5)
    } else {
        tmp = (0x80000000u / (phmax + 1u));
        tmp <<= 1u;
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
    }
}
80005866:	a839                	j	80005884 <.L6>

80005868 <.L4>:
        tmp = (0x80000000u / (phmax + 1u));
80005868:	47a2                	lw	a5,8(sp)
8000586a:	0785                	addi	a5,a5,1
8000586c:	80000737          	lui	a4,0x80000
80005870:	02f757b3          	divu	a5,a4,a5
80005874:	ce3e                	sw	a5,28(sp)
        tmp <<= 1u;
80005876:	47f2                	lw	a5,28(sp)
80005878:	0786                	slli	a5,a5,0x1
8000587a:	ce3e                	sw	a5,28(sp)
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
8000587c:	47b2                	lw	a5,12(sp)
8000587e:	4772                	lw	a4,28(sp)
80005880:	22e7a823          	sw	a4,560(a5)

80005884 <.L6>:
}
80005884:	0001                	nop
80005886:	6105                	addi	sp,sp,32
80005888:	8082                	ret

Disassembly of section .text.qeiv2_reset_counter:

8000588a <qeiv2_reset_counter>:
 * @brief reset zcnt, spdcnt and tmrcnt to 0, reset phcnt to phidx.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_reset_counter(QEIV2_Type *qeiv2_x)
{
8000588a:	1141                	addi	sp,sp,-16
8000588c:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR |= QEIV2_CR_RSTCNT_MASK;
8000588e:	47b2                	lw	a5,12(sp)
80005890:	439c                	lw	a5,0(a5)
80005892:	0107e713          	ori	a4,a5,16
80005896:	47b2                	lw	a5,12(sp)
80005898:	c398                	sw	a4,0(a5)
}
8000589a:	0001                	nop
8000589c:	0141                	addi	sp,sp,16
8000589e:	8082                	ret

Disassembly of section .text.qeiv2_release_counter:

800058a0 <qeiv2_release_counter>:
 * @brief release counter.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_release_counter(QEIV2_Type *qeiv2_x)
{
800058a0:	1141                	addi	sp,sp,-16
800058a2:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR &= ~QEIV2_CR_RSTCNT_MASK;
800058a4:	47b2                	lw	a5,12(sp)
800058a6:	439c                	lw	a5,0(a5)
800058a8:	fef7f713          	andi	a4,a5,-17
800058ac:	47b2                	lw	a5,12(sp)
800058ae:	c398                	sw	a4,0(a5)
}
800058b0:	0001                	nop
800058b2:	0141                	addi	sp,sp,16
800058b4:	8082                	ret

Disassembly of section .text.qeiv2_select_spd_tmr_register_content:

800058b6 <qeiv2_select_spd_tmr_register_content>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] content @ref qeiv2_spd_tmr_content_t
 */
static inline void qeiv2_select_spd_tmr_register_content(QEIV2_Type *qeiv2_x, qeiv2_spd_tmr_content_t content)
{
800058b6:	1141                	addi	sp,sp,-16
800058b8:	c62a                	sw	a0,12(sp)
800058ba:	87ae                	mv	a5,a1
800058bc:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_RD_SEL_MASK) | QEIV2_CR_RD_SEL_SET(content);
800058c0:	47b2                	lw	a5,12(sp)
800058c2:	439c                	lw	a5,0(a5)
800058c4:	ff77f713          	andi	a4,a5,-9
800058c8:	00b14783          	lbu	a5,11(sp)
800058cc:	078e                	slli	a5,a5,0x3
800058ce:	8ba1                	andi	a5,a5,8
800058d0:	8f5d                	or	a4,a4,a5
800058d2:	47b2                	lw	a5,12(sp)
800058d4:	c398                	sw	a4,0(a5)
}
800058d6:	0001                	nop
800058d8:	0141                	addi	sp,sp,16
800058da:	8082                	ret

Disassembly of section .text.qeiv2_config_mode:

800058dc <qeiv2_config_mode>:
#include "hpm_qeiv2_drv.h"
#include "hpm_enc_pos_drv.h"
#include <assert.h>

void qeiv2_config_mode(QEIV2_Type *qeiv2_x, qeiv2_mode_config_t *config)
{
800058dc:	1101                	addi	sp,sp,-32
800058de:	ce06                	sw	ra,28(sp)
800058e0:	c62a                	sw	a0,12(sp)
800058e2:	c42e                	sw	a1,8(sp)
    qeiv2_reset_counter(qeiv2_x);
800058e4:	4532                	lw	a0,12(sp)
800058e6:	3755                	jal	8000588a <qeiv2_reset_counter>
    qeiv2_set_work_mode(qeiv2_x, config->work_mode);
800058e8:	47a2                	lw	a5,8(sp)
800058ea:	0007c783          	lbu	a5,0(a5)
800058ee:	85be                	mv	a1,a5
800058f0:	4532                	lw	a0,12(sp)
800058f2:	475030ef          	jal	80009566 <qeiv2_set_work_mode>
    qeiv2_select_spd_tmr_register_content(qeiv2_x, config->spd_tmr_content_sel);
800058f6:	47a2                	lw	a5,8(sp)
800058f8:	0017c783          	lbu	a5,1(a5)
800058fc:	85be                	mv	a1,a5
800058fe:	4532                	lw	a0,12(sp)
80005900:	3f5d                	jal	800058b6 <qeiv2_select_spd_tmr_register_content>
    qeiv2_config_z_phase_counter_mode(qeiv2_x, config->z_count_inc_mode);
80005902:	47a2                	lw	a5,8(sp)
80005904:	0027c783          	lbu	a5,2(a5)
80005908:	85be                	mv	a1,a5
8000590a:	4532                	lw	a0,12(sp)
8000590c:	3c3030ef          	jal	800094ce <qeiv2_config_z_phase_counter_mode>
    qeiv2_config_phmax_phparam(qeiv2_x, config->phcnt_max);
80005910:	47a2                	lw	a5,8(sp)
80005912:	43dc                	lw	a5,4(a5)
80005914:	85be                	mv	a1,a5
80005916:	4532                	lw	a0,12(sp)
80005918:	3735                	jal	80005844 <qeiv2_config_phmax_phparam>
    qeiv2_config_z_phase_calibration(qeiv2_x, config->phcnt_idx, config->z_cali_enable, config->z_cali_ignore_ab);
8000591a:	47a2                	lw	a5,8(sp)
8000591c:	47d8                	lw	a4,12(a5)
8000591e:	47a2                	lw	a5,8(sp)
80005920:	0087c603          	lbu	a2,8(a5)
80005924:	47a2                	lw	a5,8(sp)
80005926:	0097c783          	lbu	a5,9(a5)
8000592a:	86be                	mv	a3,a5
8000592c:	85ba                	mv	a1,a4
8000592e:	4532                	lw	a0,12(sp)
80005930:	3cf030ef          	jal	800094fe <qeiv2_config_z_phase_calibration>
    if (config->work_mode == qeiv2_work_mode_abz) {
80005934:	47a2                	lw	a5,8(sp)
80005936:	0007c783          	lbu	a5,0(a5)
8000593a:	eb91                	bnez	a5,8000594e <.L33>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
8000593c:	4785                	li	a5,1
8000593e:	4705                	li	a4,1
80005940:	4681                	li	a3,0
80005942:	4605                	li	a2,1
80005944:	4585                	li	a1,1
80005946:	4532                	lw	a0,12(sp)
80005948:	443030ef          	jal	8000958a <qeiv2_config_abz_uvw_signal_edge>
8000594c:	a8a9                	j	800059a6 <.L34>

8000594e <.L33>:
    } else if (config->work_mode == qeiv2_work_mode_pd) {
8000594e:	47a2                	lw	a5,8(sp)
80005950:	0007c703          	lbu	a4,0(a5)
80005954:	4785                	li	a5,1
80005956:	00f71b63          	bne	a4,a5,8000596c <.L35>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, false, false, true, true);
8000595a:	4785                	li	a5,1
8000595c:	4705                	li	a4,1
8000595e:	4681                	li	a3,0
80005960:	4601                	li	a2,0
80005962:	4585                	li	a1,1
80005964:	4532                	lw	a0,12(sp)
80005966:	425030ef          	jal	8000958a <qeiv2_config_abz_uvw_signal_edge>
8000596a:	a835                	j	800059a6 <.L34>

8000596c <.L35>:
    } else if (config->work_mode == qeiv2_work_mode_ud) {
8000596c:	47a2                	lw	a5,8(sp)
8000596e:	0007c703          	lbu	a4,0(a5)
80005972:	4789                	li	a5,2
80005974:	00f71b63          	bne	a4,a5,8000598a <.L36>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
80005978:	4785                	li	a5,1
8000597a:	4705                	li	a4,1
8000597c:	4681                	li	a3,0
8000597e:	4605                	li	a2,1
80005980:	4585                	li	a1,1
80005982:	4532                	lw	a0,12(sp)
80005984:	407030ef          	jal	8000958a <qeiv2_config_abz_uvw_signal_edge>
80005988:	a839                	j	800059a6 <.L34>

8000598a <.L36>:
    } else if (config->work_mode == qeiv2_work_mode_uvw) {
8000598a:	47a2                	lw	a5,8(sp)
8000598c:	0007c703          	lbu	a4,0(a5)
80005990:	478d                	li	a5,3
80005992:	00f71a63          	bne	a4,a5,800059a6 <.L34>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, true, true, true);
80005996:	4785                	li	a5,1
80005998:	4705                	li	a4,1
8000599a:	4685                	li	a3,1
8000599c:	4605                	li	a2,1
8000599e:	4585                	li	a1,1
800059a0:	4532                	lw	a0,12(sp)
800059a2:	3e9030ef          	jal	8000958a <qeiv2_config_abz_uvw_signal_edge>

800059a6 <.L34>:
    } else {
        ;
    }
    qeiv2_release_counter(qeiv2_x);
800059a6:	4532                	lw	a0,12(sp)
800059a8:	3de5                	jal	800058a0 <qeiv2_release_counter>
}
800059aa:	0001                	nop
800059ac:	40f2                	lw	ra,28(sp)
800059ae:	6105                	addi	sp,sp,32
800059b0:	8082                	ret

Disassembly of section .text.qeiv2_config_filter:

800059b2 <qeiv2_config_filter>:

    return status_success;
}

void qeiv2_config_filter(QEIV2_Type *qeiv2_x, qeiv2_filter_phase_t phase, bool outinv, qeiv2_filter_mode_t mode, bool sync, uint32_t filtlen)
{
800059b2:	1101                	addi	sp,sp,-32
800059b4:	c62a                	sw	a0,12(sp)
800059b6:	c23e                	sw	a5,4(sp)
800059b8:	87ae                	mv	a5,a1
800059ba:	00f105a3          	sb	a5,11(sp)
800059be:	87b2                	mv	a5,a2
800059c0:	00f10523          	sb	a5,10(sp)
800059c4:	87b6                	mv	a5,a3
800059c6:	00f104a3          	sb	a5,9(sp)
800059ca:	87ba                	mv	a5,a4
800059cc:	00f10423          	sb	a5,8(sp)
    uint32_t len = filtlen;
800059d0:	4792                	lw	a5,4(sp)
800059d2:	ce3e                	sw	a5,28(sp)
    uint8_t shift;
    for (shift = 0; shift <= 7u; shift++) {
800059d4:	00010da3          	sb	zero,27(sp)
800059d8:	a00d                	j	800059fa <.L81>

800059da <.L85>:
        if (shift > 0) {
800059da:	01b14783          	lbu	a5,27(sp)
800059de:	c781                	beqz	a5,800059e6 <.L82>
            len >>= 1u;
800059e0:	47f2                	lw	a5,28(sp)
800059e2:	8385                	srli	a5,a5,0x1
800059e4:	ce3e                	sw	a5,28(sp)

800059e6 <.L82>:
        }
        if (len <= 0x1FFu) {
800059e6:	4772                	lw	a4,28(sp)
800059e8:	1ff00793          	li	a5,511
800059ec:	00e7fd63          	bgeu	a5,a4,80005a06 <.L87>
    for (shift = 0; shift <= 7u; shift++) {
800059f0:	01b14783          	lbu	a5,27(sp)
800059f4:	0785                	addi	a5,a5,1
800059f6:	00f10da3          	sb	a5,27(sp)

800059fa <.L81>:
800059fa:	01b14703          	lbu	a4,27(sp)
800059fe:	479d                	li	a5,7
80005a00:	fce7fde3          	bgeu	a5,a4,800059da <.L85>
80005a04:	a011                	j	80005a08 <.L84>

80005a06 <.L87>:
            break;
80005a06:	0001                	nop

80005a08 <.L84>:
        }
    }
    if (len > 0x1FFu) {
80005a08:	4772                	lw	a4,28(sp)
80005a0a:	1ff00793          	li	a5,511
80005a0e:	00e7f863          	bgeu	a5,a4,80005a1e <.L86>
        len = 0x1FFu;
80005a12:	1ff00793          	li	a5,511
80005a16:	ce3e                	sw	a5,28(sp)
        shift = 7u;
80005a18:	479d                	li	a5,7
80005a1a:	00f10da3          	sb	a5,27(sp)

80005a1e <.L86>:
    }

    qeiv2_x->FILT_CFG[phase] =
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
80005a1e:	00a14783          	lbu	a5,10(sp)
80005a22:	01079713          	slli	a4,a5,0x10
80005a26:	67c1                	lui	a5,0x10
80005a28:	8f7d                	and	a4,a4,a5
80005a2a:	00914783          	lbu	a5,9(sp)
80005a2e:	07b6                	slli	a5,a5,0xd
80005a30:	0807c7b3          	zext.h	a5,a5
80005a34:	8f5d                	or	a4,a4,a5
80005a36:	00814783          	lbu	a5,8(sp)
80005a3a:	00c79693          	slli	a3,a5,0xc
80005a3e:	6785                	lui	a5,0x1
80005a40:	8ff5                	and	a5,a5,a3
80005a42:	00f766b3          	or	a3,a4,a5
80005a46:	01b14783          	lbu	a5,27(sp)
80005a4a:	00979713          	slli	a4,a5,0x9
80005a4e:	47f2                	lw	a5,28(sp)
80005a50:	8f5d                	or	a4,a4,a5
80005a52:	6785                	lui	a5,0x1
80005a54:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80005a56:	8f7d                	and	a4,a4,a5
    qeiv2_x->FILT_CFG[phase] =
80005a58:	00b14783          	lbu	a5,11(sp)
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
80005a5c:	8f55                	or	a4,a4,a3
    qeiv2_x->FILT_CFG[phase] =
80005a5e:	46b2                	lw	a3,12(sp)
80005a60:	02478793          	addi	a5,a5,36
80005a64:	078a                	slli	a5,a5,0x2
80005a66:	97b6                	add	a5,a5,a3
80005a68:	c398                	sw	a4,0(a5)
}
80005a6a:	0001                	nop
80005a6c:	6105                	addi	sp,sp,32
80005a6e:	8082                	ret

Disassembly of section .text.hpm_mcl_abz_get_theta:

80005a70 <hpm_mcl_abz_get_theta>:
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
#include "hpm_qeiv2_drv.h"
#endif

hpm_mcl_stat_t hpm_mcl_abz_get_theta(void *qei_base, uint32_t phase_count, float deta_theta, float *theta)
{
80005a70:	7179                	addi	sp,sp,-48
80005a72:	d606                	sw	ra,44(sp)
80005a74:	c62a                	sw	a0,12(sp)
80005a76:	c42e                	sw	a1,8(sp)
80005a78:	e22a                	fsw	fa0,4(sp)
80005a7a:	c032                	sw	a2,0(sp)
    uint32_t  pos;
    float angle = 0.0;
80005a7c:	ce02                	sw	zero,28(sp)

    MCL_ASSERT_OPT(theta != NULL, mcl_invalid_pointer);
80005a7e:	4782                	lw	a5,0(sp)
80005a80:	eb91                	bnez	a5,80005a94 <.L6>
80005a82:	46d1                	li	a3,20
80005a84:	ad818613          	addi	a2,gp,-1320 # 80003370 <.LC0>
80005a88:	458d                	li	a1,3
80005a8a:	b2418513          	addi	a0,gp,-1244 # 800033bc <.LC1>
80005a8e:	2769                	jal	80006218 <printf>
80005a90:	478d                	li	a5,3
80005a92:	a02d                	j	80005abc <.L7>

80005a94 <.L6>:
#ifdef HPMSOC_HAS_HPMSDK_QEI
    pos = qei_get_current_phase_phcnt((QEI_Type *)qei_base);
#endif
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
    pos = qeiv2_get_current_phase_phcnt((QEIV2_Type *)qei_base);
80005a94:	4532                	lw	a0,12(sp)
80005a96:	4a9030ef          	jal	8000973e <qeiv2_get_current_phase_phcnt>
80005a9a:	cc2a                	sw	a0,24(sp)
#endif
    angle = pos % phase_count;
80005a9c:	4762                	lw	a4,24(sp)
80005a9e:	47a2                	lw	a5,8(sp)
80005aa0:	02f777b3          	remu	a5,a4,a5
80005aa4:	d017f7d3          	fcvt.s.wu	fa5,a5
80005aa8:	ee3e                	fsw	fa5,28(sp)
    angle *= deta_theta;
80005aaa:	6772                	flw	fa4,28(sp)
80005aac:	6792                	flw	fa5,4(sp)
80005aae:	10f777d3          	fmul.s	fa5,fa4,fa5
80005ab2:	ee3e                	fsw	fa5,28(sp)
    *theta = angle;
80005ab4:	4782                	lw	a5,0(sp)
80005ab6:	67f2                	flw	fa5,28(sp)
80005ab8:	e39c                	fsw	fa5,0(a5)

    return mcl_success;
80005aba:	4781                	li	a5,0

80005abc <.L7>:
}
80005abc:	853e                	mv	a0,a5
80005abe:	50b2                	lw	ra,44(sp)
80005ac0:	6145                	addi	sp,sp,48
80005ac2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_xtoa:

80005ac4 <__SEGGER_RTL_xtoa>:
80005ac4:	882e                	mv	a6,a1
80005ac6:	ca91                	beqz	a3,80005ada <__SEGGER_RTL_xtoa+0x16>
80005ac8:	00180693          	addi	a3,a6,1
80005acc:	02d00593          	li	a1,45
80005ad0:	00b80023          	sb	a1,0(a6)
80005ad4:	40a00533          	neg	a0,a0
80005ad8:	a011                	j	80005adc <__SEGGER_RTL_xtoa+0x18>
80005ada:	86c2                	mv	a3,a6
80005adc:	ffe68713          	addi	a4,a3,-2 # f3fffffe <__AHB_SRAM_segment_end__+0x3df7ffe>
80005ae0:	48a5                	li	a7,9
80005ae2:	85aa                	mv	a1,a0
80005ae4:	02c55533          	divu	a0,a0,a2
80005ae8:	02c507b3          	mul	a5,a0,a2
80005aec:	40f587b3          	sub	a5,a1,a5
80005af0:	00f8e563          	bltu	a7,a5,80005afa <__SEGGER_RTL_xtoa+0x36>
80005af4:	03078793          	addi	a5,a5,48
80005af8:	a019                	j	80005afe <__SEGGER_RTL_xtoa+0x3a>
80005afa:	05778793          	addi	a5,a5,87
80005afe:	00f70123          	sb	a5,2(a4) # 80000002 <_extram_size+0x7e000002>
80005b02:	0705                	addi	a4,a4,1
80005b04:	fcc5ffe3          	bgeu	a1,a2,80005ae2 <__SEGGER_RTL_xtoa+0x1e>
80005b08:	00070123          	sb	zero,2(a4)
80005b0c:	0006c503          	lbu	a0,0(a3)
80005b10:	85ba                	mv	a1,a4
80005b12:	00174603          	lbu	a2,1(a4)
80005b16:	00a700a3          	sb	a0,1(a4)
80005b1a:	00168513          	addi	a0,a3,1
80005b1e:	00c68023          	sb	a2,0(a3)
80005b22:	177d                	addi	a4,a4,-1
80005b24:	86aa                	mv	a3,a0
80005b26:	feb563e3          	bltu	a0,a1,80005b0c <__SEGGER_RTL_xtoa+0x48>
80005b2a:	8542                	mv	a0,a6
80005b2c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_X_assert:

80005b2e <__SEGGER_RTL_X_assert>:
80005b2e:	1101                	addi	sp,sp,-32
80005b30:	ce06                	sw	ra,28(sp)
80005b32:	cc22                	sw	s0,24(sp)
80005b34:	ca26                	sw	s1,20(sp)
80005b36:	86b2                	mv	a3,a2
80005b38:	842e                	mv	s0,a1
80005b3a:	84aa                	mv	s1,a0
80005b3c:	004c                	addi	a1,sp,4
80005b3e:	4629                	li	a2,10
80005b40:	8536                	mv	a0,a3
80005b42:	46f030ef          	jal	800097b0 <itoa>
80005b46:	8522                	mv	a0,s0
80005b48:	4f7030ef          	jal	8000983e <__SEGGER_RTL_puts_no_nl>
80005b4c:	8000a537          	lui	a0,0x8000a
80005b50:	53750513          	addi	a0,a0,1335 # 8000a537 <.L.str>
80005b54:	4eb030ef          	jal	8000983e <__SEGGER_RTL_puts_no_nl>
80005b58:	0048                	addi	a0,sp,4
80005b5a:	4e5030ef          	jal	8000983e <__SEGGER_RTL_puts_no_nl>
80005b5e:	d5b18513          	addi	a0,gp,-677 # 800035f3 <.L.str.1>
80005b62:	4dd030ef          	jal	8000983e <__SEGGER_RTL_puts_no_nl>
80005b66:	8526                	mv	a0,s1
80005b68:	4d7030ef          	jal	8000983e <__SEGGER_RTL_puts_no_nl>
80005b6c:	8000a537          	lui	a0,0x8000a
80005b70:	53950513          	addi	a0,a0,1337 # 8000a539 <.L.str.2>
80005b74:	4cb030ef          	jal	8000983e <__SEGGER_RTL_puts_no_nl>
80005b78:	465030ef          	jal	800097dc <abort>

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_DFL:

80005b7c <__SEGGER_RTL_SIGNAL_SIG_DFL>:
80005b7c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_ERR:

80005b7e <__SEGGER_RTL_SIGNAL_SIG_ERR>:
80005b7e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_IGN:

80005b80 <__SEGGER_RTL_SIGNAL_SIG_IGN>:
80005b80:	8082                	ret

Disassembly of section .text.libc.__ledf2:

80005b82 <__ledf2>:
80005b82:	ffe007b7          	lui	a5,0xffe00
80005b86:	00159713          	slli	a4,a1,0x1
80005b8a:	02e7e563          	bltu	a5,a4,80005bb4 <.L__ledf2_not_less_equal>
80005b8e:	00169713          	slli	a4,a3,0x1
80005b92:	02e7e163          	bltu	a5,a4,80005bb4 <.L__ledf2_not_less_equal>
80005b96:	00d5e733          	or	a4,a1,a3
80005b9a:	00171793          	slli	a5,a4,0x1
80005b9e:	8fc9                	or	a5,a5,a0
80005ba0:	8fd1                	or	a5,a5,a2
80005ba2:	c38d                	beqz	a5,80005bc4 <.L__ledf2_less_equal>
80005ba4:	00074a63          	bltz	a4,80005bb8 <.L__ledf2_negative>
80005ba8:	00d5ee63          	bltu	a1,a3,80005bc4 <.L__ledf2_less_equal>
80005bac:	00d59463          	bne	a1,a3,80005bb4 <.L__ledf2_not_less_equal>
80005bb0:	00a67a63          	bgeu	a2,a0,80005bc4 <.L__ledf2_less_equal>

80005bb4 <.L__ledf2_not_less_equal>:
80005bb4:	4505                	li	a0,1
80005bb6:	8082                	ret

80005bb8 <.L__ledf2_negative>:
80005bb8:	00b6e663          	bltu	a3,a1,80005bc4 <.L__ledf2_less_equal>
80005bbc:	feb69ce3          	bne	a3,a1,80005bb4 <.L__ledf2_not_less_equal>
80005bc0:	fec56ae3          	bltu	a0,a2,80005bb4 <.L__ledf2_not_less_equal>

80005bc4 <.L__ledf2_less_equal>:
80005bc4:	557d                	li	a0,-1
80005bc6:	8082                	ret

Disassembly of section .text.libc.__floatundisf:

80005bc8 <__floatundisf>:
80005bc8:	e581                	bnez	a1,80005bd0 <.L__floatundisf_big>
80005bca:	d0157553          	fcvt.s.wu	fa0,a0
80005bce:	8082                	ret

80005bd0 <.L__floatundisf_big>:
80005bd0:	c9ad                	beqz	a1,80005c42 <.L__floatundisf_high_word_zero>
80005bd2:	4701                	li	a4,0
80005bd4:	0105d693          	srli	a3,a1,0x10
80005bd8:	e299                	bnez	a3,80005bde <.Ltmp30>
80005bda:	0741                	addi	a4,a4,16
80005bdc:	05c2                	slli	a1,a1,0x10

80005bde <.Ltmp30>:
80005bde:	0185d693          	srli	a3,a1,0x18
80005be2:	e299                	bnez	a3,80005be8 <.Ltmp31>
80005be4:	0721                	addi	a4,a4,8
80005be6:	05a2                	slli	a1,a1,0x8

80005be8 <.Ltmp31>:
80005be8:	01c5d693          	srli	a3,a1,0x1c
80005bec:	e299                	bnez	a3,80005bf2 <.Ltmp32>
80005bee:	0711                	addi	a4,a4,4
80005bf0:	0592                	slli	a1,a1,0x4

80005bf2 <.Ltmp32>:
80005bf2:	01e5d693          	srli	a3,a1,0x1e
80005bf6:	e299                	bnez	a3,80005bfc <.Ltmp33>
80005bf8:	0709                	addi	a4,a4,2
80005bfa:	058a                	slli	a1,a1,0x2

80005bfc <.Ltmp33>:
80005bfc:	0005c463          	bltz	a1,80005c04 <.Ltmp34>
80005c00:	0705                	addi	a4,a4,1
80005c02:	0586                	slli	a1,a1,0x1

80005c04 <.Ltmp34>:
80005c04:	fff74613          	not	a2,a4
80005c08:	00c556b3          	srl	a3,a0,a2
80005c0c:	8285                	srli	a3,a3,0x1
80005c0e:	8dd5                	or	a1,a1,a3
80005c10:	00e51533          	sll	a0,a0,a4
80005c14:	0be60613          	addi	a2,a2,190
80005c18:	00a03533          	snez	a0,a0
80005c1c:	8dc9                	or	a1,a1,a0

80005c1e <.L__floatundisf_round_and_pack>:
80005c1e:	065e                	slli	a2,a2,0x17
80005c20:	0085d513          	srli	a0,a1,0x8
80005c24:	05de                	slli	a1,a1,0x17
80005c26:	0005a333          	sltz	t1,a1
80005c2a:	95ae                	add	a1,a1,a1
80005c2c:	959a                	add	a1,a1,t1
80005c2e:	0005d663          	bgez	a1,80005c3a <.L__floatundisf_round_down>
80005c32:	95ae                	add	a1,a1,a1
80005c34:	00b035b3          	snez	a1,a1
80005c38:	952e                	add	a0,a0,a1

80005c3a <.L__floatundisf_round_down>:
80005c3a:	9532                	add	a0,a0,a2

80005c3c <.L__floatundisf_done>:
80005c3c:	f0050553          	fmv.w.x	fa0,a0
80005c40:	8082                	ret

80005c42 <.L__floatundisf_high_word_zero>:
80005c42:	dd6d                	beqz	a0,80005c3c <.L__floatundisf_done>
80005c44:	09d00613          	li	a2,157
80005c48:	01055693          	srli	a3,a0,0x10
80005c4c:	e299                	bnez	a3,80005c52 <.Ltmp35>
80005c4e:	0542                	slli	a0,a0,0x10
80005c50:	1641                	addi	a2,a2,-16

80005c52 <.Ltmp35>:
80005c52:	01855693          	srli	a3,a0,0x18
80005c56:	e299                	bnez	a3,80005c5c <.Ltmp36>
80005c58:	0522                	slli	a0,a0,0x8
80005c5a:	1661                	addi	a2,a2,-8

80005c5c <.Ltmp36>:
80005c5c:	01c55693          	srli	a3,a0,0x1c
80005c60:	e299                	bnez	a3,80005c66 <.Ltmp37>
80005c62:	0512                	slli	a0,a0,0x4
80005c64:	1671                	addi	a2,a2,-4

80005c66 <.Ltmp37>:
80005c66:	01e55693          	srli	a3,a0,0x1e
80005c6a:	e299                	bnez	a3,80005c70 <.Ltmp38>
80005c6c:	050a                	slli	a0,a0,0x2
80005c6e:	1679                	addi	a2,a2,-2

80005c70 <.Ltmp38>:
80005c70:	00054463          	bltz	a0,80005c78 <.Ltmp39>
80005c74:	0506                	slli	a0,a0,0x1
80005c76:	167d                	addi	a2,a2,-1

80005c78 <.Ltmp39>:
80005c78:	85aa                	mv	a1,a0
80005c7a:	4501                	li	a0,0
80005c7c:	b74d                	j	80005c1e <.L__floatundisf_round_and_pack>

Disassembly of section .text.libc.__extendsfdf2:

80005c7e <__extendsfdf2>:
80005c7e:	e0050553          	fmv.x.w	a0,fa0
80005c82:	00151293          	slli	t0,a0,0x1
80005c86:	010006b7          	lui	a3,0x1000
80005c8a:	02d2ea63          	bltu	t0,a3,80005cbe <.L__extendsfdf2_subnormal>
80005c8e:	0042d593          	srli	a1,t0,0x4
80005c92:	38000637          	lui	a2,0x38000
80005c96:	95b2                	add	a1,a1,a2
80005c98:	01f55693          	srli	a3,a0,0x1f
80005c9c:	06fe                	slli	a3,a3,0x1f
80005c9e:	8dd5                	or	a1,a1,a3
80005ca0:	0576                	slli	a0,a0,0x1d
80005ca2:	ff0006b7          	lui	a3,0xff000
80005ca6:	00d2f363          	bgeu	t0,a3,80005cac <.L__extendsfdf2_inf_nan>
80005caa:	8082                	ret

80005cac <.L__extendsfdf2_inf_nan>:
80005cac:	38000637          	lui	a2,0x38000
80005cb0:	95b2                	add	a1,a1,a2
80005cb2:	00d28563          	beq	t0,a3,80005cbc <.L__extendsfdf2_ret>
80005cb6:	00080637          	lui	a2,0x80
80005cba:	8dd1                	or	a1,a1,a2

80005cbc <.L__extendsfdf2_ret>:
80005cbc:	8082                	ret

80005cbe <.L__extendsfdf2_subnormal>:
80005cbe:	01f55593          	srli	a1,a0,0x1f
80005cc2:	05fe                	slli	a1,a1,0x1f
80005cc4:	4501                	li	a0,0
80005cc6:	8082                	ret

Disassembly of section .text.libc.__truncdfsf2:

80005cc8 <__truncdfsf2>:
80005cc8:	00159693          	slli	a3,a1,0x1
80005ccc:	82d5                	srli	a3,a3,0x15
80005cce:	7ff00613          	li	a2,2047
80005cd2:	04c68a63          	beq	a3,a2,80005d26 <.L__truncdfsf2_inf_nan>
80005cd6:	c8068693          	addi	a3,a3,-896 # fefffc80 <__AHB_SRAM_segment_end__+0xedf7c80>
80005cda:	04d05063          	blez	a3,80005d1a <.L__truncdfsf2_underflow>
80005cde:	0ff00613          	li	a2,255
80005ce2:	04c6f663          	bgeu	a3,a2,80005d2e <.L__truncdfsf2_inf>
80005ce6:	06de                	slli	a3,a3,0x17
80005ce8:	01f5d613          	srli	a2,a1,0x1f
80005cec:	067e                	slli	a2,a2,0x1f
80005cee:	8ed1                	or	a3,a3,a2
80005cf0:	05b2                	slli	a1,a1,0xc
80005cf2:	01455613          	srli	a2,a0,0x14
80005cf6:	8dd1                	or	a1,a1,a2
80005cf8:	81a5                	srli	a1,a1,0x9
80005cfa:	00251613          	slli	a2,a0,0x2
80005cfe:	00062733          	sltz	a4,a2
80005d02:	9632                	add	a2,a2,a2
80005d04:	000627b3          	sltz	a5,a2
80005d08:	9632                	add	a2,a2,a2
80005d0a:	963a                	add	a2,a2,a4
80005d0c:	c211                	beqz	a2,80005d10 <.L__truncdfsf2_no_round_tie>
80005d0e:	95be                	add	a1,a1,a5

80005d10 <.L__truncdfsf2_no_round_tie>:
80005d10:	00d58533          	add	a0,a1,a3
80005d14:	f0050553          	fmv.w.x	fa0,a0
80005d18:	8082                	ret

80005d1a <.L__truncdfsf2_underflow>:
80005d1a:	01f5d513          	srli	a0,a1,0x1f
80005d1e:	057e                	slli	a0,a0,0x1f
80005d20:	f0050553          	fmv.w.x	fa0,a0
80005d24:	8082                	ret

80005d26 <.L__truncdfsf2_inf_nan>:
80005d26:	00c59693          	slli	a3,a1,0xc
80005d2a:	8ec9                	or	a3,a3,a0
80005d2c:	ea91                	bnez	a3,80005d40 <.L__truncdfsf2_nan>

80005d2e <.L__truncdfsf2_inf>:
80005d2e:	81fd                	srli	a1,a1,0x1f
80005d30:	05fe                	slli	a1,a1,0x1f
80005d32:	7f800537          	lui	a0,0x7f800
80005d36:	8d4d                	or	a0,a0,a1
80005d38:	4581                	li	a1,0
80005d3a:	f0050553          	fmv.w.x	fa0,a0
80005d3e:	8082                	ret

80005d40 <.L__truncdfsf2_nan>:
80005d40:	800006b7          	lui	a3,0x80000
80005d44:	00d5f633          	and	a2,a1,a3
80005d48:	058e                	slli	a1,a1,0x3
80005d4a:	8175                	srli	a0,a0,0x1d
80005d4c:	8d4d                	or	a0,a0,a1
80005d4e:	0506                	slli	a0,a0,0x1
80005d50:	8105                	srli	a0,a0,0x1
80005d52:	8d51                	or	a0,a0,a2
80005d54:	82a5                	srli	a3,a3,0x9
80005d56:	8d55                	or	a0,a0,a3
80005d58:	f0050553          	fmv.w.x	fa0,a0
80005d5c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnan:

80005d5e <__SEGGER_RTL_float32_isnan>:
80005d5e:	e0051553          	fclass.s	a0,fa0
80005d62:	30057513          	andi	a0,a0,768
80005d66:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isinf:

80005d68 <__SEGGER_RTL_float32_isinf>:
80005d68:	e0051553          	fclass.s	a0,fa0
80005d6c:	08157513          	andi	a0,a0,129
80005d70:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnormal:

80005d72 <__SEGGER_RTL_float32_isnormal>:
80005d72:	e0051553          	fclass.s	a0,fa0
80005d76:	04257513          	andi	a0,a0,66
80005d7a:	8082                	ret

Disassembly of section .text.libc.frexpf:

80005d7c <frexpf>:
80005d7c:	e00505d3          	fmv.x.w	a1,fa0
80005d80:	0175d613          	srli	a2,a1,0x17
80005d84:	0ff67613          	zext.b	a2,a2
80005d88:	0ff00693          	li	a3,255
80005d8c:	00d60363          	beq	a2,a3,80005d92 <frexpf+0x16>
80005d90:	e601                	bnez	a2,80005d98 <frexpf+0x1c>
80005d92:	00052023          	sw	zero,0(a0) # 7f800000 <_extram_size+0x7d800000>
80005d96:	8082                	ret
80005d98:	f8260613          	addi	a2,a2,-126 # 7ff82 <__DLM_segment_size__+0x3ff82>
80005d9c:	c110                	sw	a2,0(a0)
80005d9e:	80800537          	lui	a0,0x80800
80005da2:	157d                	addi	a0,a0,-1 # 807fffff <__FLASH_segment_used_end__+0x7f4ff7>
80005da4:	8d6d                	and	a0,a0,a1
80005da6:	3f0005b7          	lui	a1,0x3f000
80005daa:	8d4d                	or	a0,a0,a1
80005dac:	f0050553          	fmv.w.x	fa0,a0
80005db0:	8082                	ret

Disassembly of section .text.libc.fabs:

80005db2 <fabs>:
80005db2:	0586                	slli	a1,a1,0x1
80005db4:	8185                	srli	a1,a1,0x1
80005db6:	8082                	ret

Disassembly of section .text.libc.fmodf:

80005db8 <fmodf>:
80005db8:	e0051553          	fclass.s	a0,fa0
80005dbc:	3bf57593          	andi	a1,a0,959
80005dc0:	e1e5                	bnez	a1,80005ea0 <fmodf+0xe8>
80005dc2:	e00595d3          	fclass.s	a1,fa1
80005dc6:	3bf5f593          	andi	a1,a1,959
80005dca:	e9f9                	bnez	a1,80005ea0 <fmodf+0xe8>
80005dcc:	e0058653          	fmv.x.w	a2,fa1
80005dd0:	e0050753          	fmv.x.w	a4,fa0
80005dd4:	80000537          	lui	a0,0x80000
80005dd8:	00171593          	slli	a1,a4,0x1
80005ddc:	0015d693          	srli	a3,a1,0x1
80005de0:	00a77833          	and	a6,a4,a0
80005de4:	0cd67963          	bgeu	a2,a3,80005eb6 <fmodf+0xfe>
80005de8:	008007b7          	lui	a5,0x800
80005dec:	81e1                	srli	a1,a1,0x18
80005dee:	fff78513          	addi	a0,a5,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005df2:	c589                	beqz	a1,80005dfc <fmodf+0x44>
80005df4:	00a776b3          	and	a3,a4,a0
80005df8:	8edd                	or	a3,a3,a5
80005dfa:	a831                	j	80005e16 <fmodf+0x5e>
80005dfc:	0176d593          	srli	a1,a3,0x17
80005e00:	e991                	bnez	a1,80005e14 <fmodf+0x5c>
80005e02:	8736                	mv	a4,a3
80005e04:	00171693          	slli	a3,a4,0x1
80005e08:	01675793          	srli	a5,a4,0x16
80005e0c:	15fd                	addi	a1,a1,-1 # 3effffff <_extram_size+0x3cffffff>
80005e0e:	8736                	mv	a4,a3
80005e10:	dbf5                	beqz	a5,80005e04 <fmodf+0x4c>
80005e12:	a011                	j	80005e16 <fmodf+0x5e>
80005e14:	4581                	li	a1,0
80005e16:	00161713          	slli	a4,a2,0x1
80005e1a:	8361                	srli	a4,a4,0x18
80005e1c:	c711                	beqz	a4,80005e28 <fmodf+0x70>
80005e1e:	8d71                	and	a0,a0,a2
80005e20:	00800637          	lui	a2,0x800
80005e24:	8e49                	or	a2,a2,a0
80005e26:	a829                	j	80005e40 <fmodf+0x88>
80005e28:	4701                	li	a4,0
80005e2a:	01765513          	srli	a0,a2,0x17
80005e2e:	e909                	bnez	a0,80005e40 <fmodf+0x88>
80005e30:	87b2                	mv	a5,a2
80005e32:	00179613          	slli	a2,a5,0x1
80005e36:	0167d513          	srli	a0,a5,0x16
80005e3a:	177d                	addi	a4,a4,-1
80005e3c:	87b2                	mv	a5,a2
80005e3e:	d975                	beqz	a0,80005e32 <fmodf+0x7a>
80005e40:	02b75063          	bge	a4,a1,80005e60 <fmodf+0xa8>
80005e44:	40c687b3          	sub	a5,a3,a2
80005e48:	0007c563          	bltz	a5,80005e52 <fmodf+0x9a>
80005e4c:	02c68063          	beq	a3,a2,80005e6c <fmodf+0xb4>
80005e50:	a011                	j	80005e54 <fmodf+0x9c>
80005e52:	87b6                	mv	a5,a3
80005e54:	15fd                	addi	a1,a1,-1
80005e56:	00179693          	slli	a3,a5,0x1
80005e5a:	feb745e3          	blt	a4,a1,80005e44 <fmodf+0x8c>
80005e5e:	85ba                	mv	a1,a4
80005e60:	40c68733          	sub	a4,a3,a2
80005e64:	00074763          	bltz	a4,80005e72 <fmodf+0xba>
80005e68:	00c69663          	bne	a3,a2,80005e74 <fmodf+0xbc>
80005e6c:	f0080553          	fmv.w.x	fa0,a6
80005e70:	8082                	ret
80005e72:	8736                	mv	a4,a3
80005e74:	01775513          	srli	a0,a4,0x17
80005e78:	e909                	bnez	a0,80005e8a <fmodf+0xd2>
80005e7a:	00171613          	slli	a2,a4,0x1
80005e7e:	01675513          	srli	a0,a4,0x16
80005e82:	15fd                	addi	a1,a1,-1
80005e84:	8732                	mv	a4,a2
80005e86:	d975                	beqz	a0,80005e7a <fmodf+0xc2>
80005e88:	a011                	j	80005e8c <fmodf+0xd4>
80005e8a:	863a                	mv	a2,a4
80005e8c:	02b05863          	blez	a1,80005ebc <fmodf+0x104>
80005e90:	fff58693          	addi	a3,a1,-1
80005e94:	06de                	slli	a3,a3,0x17
80005e96:	96c2                	add	a3,a3,a6
80005e98:	9636                	add	a2,a2,a3
80005e9a:	f0060553          	fmv.w.x	fa0,a2
80005e9e:	8082                	ret
80005ea0:	30057593          	andi	a1,a0,768
80005ea4:	fded                	bnez	a1,80005e9e <fmodf+0xe6>
80005ea6:	e00595d3          	fclass.s	a1,fa1
80005eaa:	3005f613          	andi	a2,a1,768
80005eae:	ce09                	beqz	a2,80005ec8 <fmodf+0x110>
80005eb0:	20b58553          	fmv.s	fa0,fa1
80005eb4:	8082                	ret
80005eb6:	fad60be3          	beq	a2,a3,80005e6c <fmodf+0xb4>
80005eba:	b7d5                	j	80005e9e <fmodf+0xe6>
80005ebc:	4681                	li	a3,0
80005ebe:	4505                	li	a0,1
80005ec0:	8d0d                	sub	a0,a0,a1
80005ec2:	00a65633          	srl	a2,a2,a0
80005ec6:	b7f9                	j	80005e94 <fmodf+0xdc>
80005ec8:	f00007d3          	fmv.w.x	fa5,zero
80005ecc:	a0f52653          	feq.s	a2,fa0,fa5
80005ed0:	c601                	beqz	a2,80005ed8 <fmodf+0x120>
80005ed2:	a0f5a653          	feq.s	a2,fa1,fa5
80005ed6:	d661                	beqz	a2,80005e9e <fmodf+0xe6>
80005ed8:	08157513          	andi	a0,a0,129
80005edc:	c511                	beqz	a0,80005ee8 <fmodf+0x130>
80005ede:	7fc00537          	lui	a0,0x7fc00
80005ee2:	f0050553          	fmv.w.x	fa0,a0
80005ee6:	8082                	ret
80005ee8:	0815f513          	andi	a0,a1,129
80005eec:	f94d                	bnez	a0,80005e9e <fmodf+0xe6>
80005eee:	e0058553          	fmv.x.w	a0,fa1
80005ef2:	0506                	slli	a0,a0,0x1
80005ef4:	00155613          	srli	a2,a0,0x1
80005ef8:	ec061ce3          	bnez	a2,80005dd0 <fmodf+0x18>
80005efc:	b7cd                	j	80005ede <fmodf+0x126>

Disassembly of section .text.libc.abs:

80005efe <abs>:
80005efe:	41f55593          	srai	a1,a0,0x1f
80005f02:	8d2d                	xor	a0,a0,a1
80005f04:	8d0d                	sub	a0,a0,a1
80005f06:	8082                	ret

Disassembly of section .text.libc.memcpy:

80005f08 <memcpy>:
80005f08:	c251                	beqz	a2,80005f8c <.Lmemcpy_done>
80005f0a:	87aa                	mv	a5,a0
80005f0c:	00b546b3          	xor	a3,a0,a1
80005f10:	06fa                	slli	a3,a3,0x1e
80005f12:	e2bd                	bnez	a3,80005f78 <.Lmemcpy_byte_copy>
80005f14:	01e51693          	slli	a3,a0,0x1e
80005f18:	ce81                	beqz	a3,80005f30 <.Lmemcpy_aligned>

80005f1a <.Lmemcpy_word_align>:
80005f1a:	00058683          	lb	a3,0(a1)
80005f1e:	00d50023          	sb	a3,0(a0) # 7fc00000 <_extram_size+0x7dc00000>
80005f22:	0585                	addi	a1,a1,1
80005f24:	0505                	addi	a0,a0,1
80005f26:	167d                	addi	a2,a2,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005f28:	c22d                	beqz	a2,80005f8a <.Lmemcpy_memcpy_end>
80005f2a:	01e51693          	slli	a3,a0,0x1e
80005f2e:	f6f5                	bnez	a3,80005f1a <.Lmemcpy_word_align>

80005f30 <.Lmemcpy_aligned>:
80005f30:	02000693          	li	a3,32
80005f34:	02d66763          	bltu	a2,a3,80005f62 <.Lmemcpy_word_copy>

80005f38 <.Lmemcpy_aligned_block_copy_loop>:
80005f38:	4198                	lw	a4,0(a1)
80005f3a:	c118                	sw	a4,0(a0)
80005f3c:	41d8                	lw	a4,4(a1)
80005f3e:	c158                	sw	a4,4(a0)
80005f40:	4598                	lw	a4,8(a1)
80005f42:	c518                	sw	a4,8(a0)
80005f44:	45d8                	lw	a4,12(a1)
80005f46:	c558                	sw	a4,12(a0)
80005f48:	4998                	lw	a4,16(a1)
80005f4a:	c918                	sw	a4,16(a0)
80005f4c:	49d8                	lw	a4,20(a1)
80005f4e:	c958                	sw	a4,20(a0)
80005f50:	4d98                	lw	a4,24(a1)
80005f52:	cd18                	sw	a4,24(a0)
80005f54:	4dd8                	lw	a4,28(a1)
80005f56:	cd58                	sw	a4,28(a0)
80005f58:	9536                	add	a0,a0,a3
80005f5a:	95b6                	add	a1,a1,a3
80005f5c:	8e15                	sub	a2,a2,a3
80005f5e:	fcd67de3          	bgeu	a2,a3,80005f38 <.Lmemcpy_aligned_block_copy_loop>

80005f62 <.Lmemcpy_word_copy>:
80005f62:	c605                	beqz	a2,80005f8a <.Lmemcpy_memcpy_end>
80005f64:	4691                	li	a3,4
80005f66:	00d66963          	bltu	a2,a3,80005f78 <.Lmemcpy_byte_copy>

80005f6a <.Lmemcpy_word_copy_loop>:
80005f6a:	4198                	lw	a4,0(a1)
80005f6c:	c118                	sw	a4,0(a0)
80005f6e:	9536                	add	a0,a0,a3
80005f70:	95b6                	add	a1,a1,a3
80005f72:	8e15                	sub	a2,a2,a3
80005f74:	fed67be3          	bgeu	a2,a3,80005f6a <.Lmemcpy_word_copy_loop>

80005f78 <.Lmemcpy_byte_copy>:
80005f78:	ca09                	beqz	a2,80005f8a <.Lmemcpy_memcpy_end>

80005f7a <.Lmemcpy_byte_copy_loop>:
80005f7a:	00058703          	lb	a4,0(a1)
80005f7e:	00e50023          	sb	a4,0(a0)
80005f82:	0585                	addi	a1,a1,1
80005f84:	0505                	addi	a0,a0,1
80005f86:	167d                	addi	a2,a2,-1
80005f88:	fa6d                	bnez	a2,80005f7a <.Lmemcpy_byte_copy_loop>

80005f8a <.Lmemcpy_memcpy_end>:
80005f8a:	853e                	mv	a0,a5

80005f8c <.Lmemcpy_done>:
80005f8c:	8082                	ret

Disassembly of section .text.libc.strnlen:

80005f8e <strnlen>:
80005f8e:	cda9                	beqz	a1,80005fe8 <strnlen+0x5a>
80005f90:	00054603          	lbu	a2,0(a0)
80005f94:	ca31                	beqz	a2,80005fe8 <strnlen+0x5a>
80005f96:	ffc57713          	andi	a4,a0,-4
80005f9a:	00357613          	andi	a2,a0,3
80005f9e:	00351693          	slli	a3,a0,0x3
80005fa2:	95b2                	add	a1,a1,a2
80005fa4:	4310                	lw	a2,0(a4)
80005fa6:	57fd                	li	a5,-1
80005fa8:	00d796b3          	sll	a3,a5,a3
80005fac:	fff6c693          	not	a3,a3
80005fb0:	4791                	li	a5,4
80005fb2:	8ed1                	or	a3,a3,a2
80005fb4:	02f5ed63          	bltu	a1,a5,80005fee <strnlen+0x60>
80005fb8:	01010637          	lui	a2,0x1010
80005fbc:	808087b7          	lui	a5,0x80808
80005fc0:	10060893          	addi	a7,a2,256 # 1010100 <_flash_size+0x10100>
80005fc4:	08078793          	addi	a5,a5,128 # 80808080 <__FLASH_segment_used_end__+0x7fd078>
80005fc8:	480d                	li	a6,3
80005fca:	863a                	mv	a2,a4
80005fcc:	40d88733          	sub	a4,a7,a3
80005fd0:	8f55                	or	a4,a4,a3
80005fd2:	8f7d                	and	a4,a4,a5
80005fd4:	00f71c63          	bne	a4,a5,80005fec <strnlen+0x5e>
80005fd8:	4254                	lw	a3,4(a2)
80005fda:	00460713          	addi	a4,a2,4
80005fde:	15f1                	addi	a1,a1,-4
80005fe0:	863a                	mv	a2,a4
80005fe2:	feb865e3          	bltu	a6,a1,80005fcc <strnlen+0x3e>
80005fe6:	a021                	j	80005fee <strnlen+0x60>
80005fe8:	4501                	li	a0,0
80005fea:	8082                	ret
80005fec:	8732                	mv	a4,a2
80005fee:	0ff6f613          	zext.b	a2,a3
80005ff2:	c215                	beqz	a2,80006016 <strnlen+0x88>
80005ff4:	6641                	lui	a2,0x10
80005ff6:	f0060613          	addi	a2,a2,-256 # ff00 <__FLASH_segment_used_size__+0x7ef8>
80005ffa:	8e75                	and	a2,a2,a3
80005ffc:	ce01                	beqz	a2,80006014 <strnlen+0x86>
80005ffe:	00ff0637          	lui	a2,0xff0
80006002:	8e75                	and	a2,a2,a3
80006004:	c205                	beqz	a2,80006024 <strnlen+0x96>
80006006:	82e1                	srli	a3,a3,0x18
80006008:	00d03633          	snez	a2,a3
8000600c:	060d                	addi	a2,a2,3 # ff0003 <__DLM_segment_end__+0xdb0003>
8000600e:	00b67663          	bgeu	a2,a1,8000601a <strnlen+0x8c>
80006012:	a029                	j	8000601c <strnlen+0x8e>
80006014:	4605                	li	a2,1
80006016:	00b66363          	bltu	a2,a1,8000601c <strnlen+0x8e>
8000601a:	862e                	mv	a2,a1
8000601c:	40a70533          	sub	a0,a4,a0
80006020:	9532                	add	a0,a0,a2
80006022:	8082                	ret
80006024:	4609                	li	a2,2
80006026:	feb67ae3          	bgeu	a2,a1,8000601a <strnlen+0x8c>
8000602a:	bfcd                	j	8000601c <strnlen+0x8e>

Disassembly of section .text.libc.__SEGGER_RTL_pow10f:

8000602c <__SEGGER_RTL_pow10f>:
8000602c:	3f8006b7          	lui	a3,0x3f800
80006030:	f00687d3          	fmv.w.x	fa5,a3
80006034:	20f78553          	fmv.s	fa0,fa5
80006038:	c505                	beqz	a0,80006060 <__SEGGER_RTL_pow10f+0x34>
8000603a:	41f55593          	srai	a1,a0,0x1f
8000603e:	00b54633          	xor	a2,a0,a1
80006042:	40b605b3          	sub	a1,a2,a1
80006046:	b4418613          	addi	a2,gp,-1212 # 800033dc <__SEGGER_RTL_aPower2f>
8000604a:	f0068553          	fmv.w.x	fa0,a3
8000604e:	0015f693          	andi	a3,a1,1
80006052:	c681                	beqz	a3,8000605a <__SEGGER_RTL_pow10f+0x2e>
80006054:	6218                	flw	fa4,0(a2)
80006056:	10e57553          	fmul.s	fa0,fa0,fa4
8000605a:	8185                	srli	a1,a1,0x1
8000605c:	0611                	addi	a2,a2,4
8000605e:	f9e5                	bnez	a1,8000604e <__SEGGER_RTL_pow10f+0x22>
80006060:	00055463          	bgez	a0,80006068 <__SEGGER_RTL_pow10f+0x3c>
80006064:	18a7f553          	fdiv.s	fa0,fa5,fa0
80006068:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_putc:

8000606a <__SEGGER_RTL_putc>:
8000606a:	1141                	addi	sp,sp,-16
8000606c:	c606                	sw	ra,12(sp)
8000606e:	c422                	sw	s0,8(sp)
80006070:	842a                	mv	s0,a0
80006072:	4908                	lw	a0,16(a0)
80006074:	00b103a3          	sb	a1,7(sp)
80006078:	c11d                	beqz	a0,8000609e <__SEGGER_RTL_putc+0x34>
8000607a:	4010                	lw	a2,0(s0)
8000607c:	4054                	lw	a3,4(s0)
8000607e:	06d67f63          	bgeu	a2,a3,800060fc <__SEGGER_RTL_putc+0x92>
80006082:	4850                	lw	a2,20(s0)
80006084:	00160693          	addi	a3,a2,1
80006088:	9532                	add	a0,a0,a2
8000608a:	c854                	sw	a3,20(s0)
8000608c:	00b50023          	sb	a1,0(a0)
80006090:	4848                	lw	a0,20(s0)
80006092:	4c0c                	lw	a1,24(s0)
80006094:	06b51463          	bne	a0,a1,800060fc <__SEGGER_RTL_putc+0x92>
80006098:	8522                	mv	a0,s0
8000609a:	2885                	jal	8000610a <__SEGGER_RTL_prin_flush>
8000609c:	a085                	j	800060fc <__SEGGER_RTL_putc+0x92>
8000609e:	4448                	lw	a0,12(s0)
800060a0:	c105                	beqz	a0,800060c0 <__SEGGER_RTL_putc+0x56>
800060a2:	4010                	lw	a2,0(s0)
800060a4:	4054                	lw	a3,4(s0)
800060a6:	04d67b63          	bgeu	a2,a3,800060fc <__SEGGER_RTL_putc+0x92>
800060aa:	00160713          	addi	a4,a2,1
800060ae:	8eb9                	xor	a3,a3,a4
800060b0:	0016b693          	seqz	a3,a3
800060b4:	16fd                	addi	a3,a3,-1 # 3f7fffff <_extram_size+0x3d7fffff>
800060b6:	8df5                	and	a1,a1,a3
800060b8:	9532                	add	a0,a0,a2
800060ba:	00b50023          	sb	a1,0(a0)
800060be:	a83d                	j	800060fc <__SEGGER_RTL_putc+0x92>
800060c0:	4408                	lw	a0,8(s0)
800060c2:	c115                	beqz	a0,800060e6 <__SEGGER_RTL_putc+0x7c>
800060c4:	4010                	lw	a2,0(s0)
800060c6:	4054                	lw	a3,4(s0)
800060c8:	02d67a63          	bgeu	a2,a3,800060fc <__SEGGER_RTL_putc+0x92>
800060cc:	00160713          	addi	a4,a2,1
800060d0:	060a                	slli	a2,a2,0x2
800060d2:	8eb9                	xor	a3,a3,a4
800060d4:	0016b693          	seqz	a3,a3
800060d8:	16fd                	addi	a3,a3,-1
800060da:	8df5                	and	a1,a1,a3
800060dc:	0ff5f593          	zext.b	a1,a1
800060e0:	9532                	add	a0,a0,a2
800060e2:	c10c                	sw	a1,0(a0)
800060e4:	a821                	j	800060fc <__SEGGER_RTL_putc+0x92>
800060e6:	5014                	lw	a3,32(s0)
800060e8:	ca91                	beqz	a3,800060fc <__SEGGER_RTL_putc+0x92>
800060ea:	4008                	lw	a0,0(s0)
800060ec:	404c                	lw	a1,4(s0)
800060ee:	00b57763          	bgeu	a0,a1,800060fc <__SEGGER_RTL_putc+0x92>
800060f2:	00710593          	addi	a1,sp,7
800060f6:	4605                	li	a2,1
800060f8:	8522                	mv	a0,s0
800060fa:	9682                	jalr	a3
800060fc:	4008                	lw	a0,0(s0)
800060fe:	0505                	addi	a0,a0,1
80006100:	c008                	sw	a0,0(s0)
80006102:	40b2                	lw	ra,12(sp)
80006104:	4422                	lw	s0,8(sp)
80006106:	0141                	addi	sp,sp,16
80006108:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_prin_flush:

8000610a <__SEGGER_RTL_prin_flush>:
8000610a:	4950                	lw	a2,20(a0)
8000610c:	ce19                	beqz	a2,8000612a <__SEGGER_RTL_prin_flush+0x20>
8000610e:	1141                	addi	sp,sp,-16
80006110:	c606                	sw	ra,12(sp)
80006112:	c422                	sw	s0,8(sp)
80006114:	842a                	mv	s0,a0
80006116:	5114                	lw	a3,32(a0)
80006118:	c681                	beqz	a3,80006120 <__SEGGER_RTL_prin_flush+0x16>
8000611a:	480c                	lw	a1,16(s0)
8000611c:	8522                	mv	a0,s0
8000611e:	9682                	jalr	a3
80006120:	00042a23          	sw	zero,20(s0)
80006124:	40b2                	lw	ra,12(sp)
80006126:	4422                	lw	s0,8(sp)
80006128:	0141                	addi	sp,sp,16
8000612a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_print_padding:

8000612c <__SEGGER_RTL_print_padding>:
8000612c:	02c05963          	blez	a2,8000615e <__SEGGER_RTL_print_padding+0x32>
80006130:	1101                	addi	sp,sp,-32
80006132:	ce06                	sw	ra,28(sp)
80006134:	cc22                	sw	s0,24(sp)
80006136:	ca26                	sw	s1,20(sp)
80006138:	c84a                	sw	s2,16(sp)
8000613a:	c64e                	sw	s3,12(sp)
8000613c:	892e                	mv	s2,a1
8000613e:	84aa                	mv	s1,a0
80006140:	00160413          	addi	s0,a2,1
80006144:	4985                	li	s3,1
80006146:	8526                	mv	a0,s1
80006148:	85ca                	mv	a1,s2
8000614a:	3705                	jal	8000606a <__SEGGER_RTL_putc>
8000614c:	147d                	addi	s0,s0,-1
8000614e:	fe89ece3          	bltu	s3,s0,80006146 <__SEGGER_RTL_print_padding+0x1a>
80006152:	40f2                	lw	ra,28(sp)
80006154:	4462                	lw	s0,24(sp)
80006156:	44d2                	lw	s1,20(sp)
80006158:	4942                	lw	s2,16(sp)
8000615a:	49b2                	lw	s3,12(sp)
8000615c:	6105                	addi	sp,sp,32
8000615e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_pre_padding:

80006160 <__SEGGER_RTL_pre_padding>:
80006160:	0105f693          	andi	a3,a1,16
80006164:	e699                	bnez	a3,80006172 <__SEGGER_RTL_pre_padding+0x12>
80006166:	2005f593          	andi	a1,a1,512
8000616a:	c589                	beqz	a1,80006174 <__SEGGER_RTL_pre_padding+0x14>
8000616c:	03000593          	li	a1,48
80006170:	bf75                	j	8000612c <__SEGGER_RTL_print_padding>
80006172:	8082                	ret
80006174:	02000593          	li	a1,32
80006178:	bf55                	j	8000612c <__SEGGER_RTL_print_padding>

Disassembly of section .text.libc.vfprintf:

8000617a <vfprintf>:
8000617a:	1141                	addi	sp,sp,-16
8000617c:	c606                	sw	ra,12(sp)
8000617e:	c422                	sw	s0,8(sp)
80006180:	c226                	sw	s1,4(sp)
80006182:	c04a                	sw	s2,0(sp)
80006184:	8932                	mv	s2,a2
80006186:	84ae                	mv	s1,a1
80006188:	842a                	mv	s0,a0
8000618a:	28c040ef          	jal	8000a416 <__SEGGER_RTL_current_locale>
8000618e:	85aa                	mv	a1,a0
80006190:	8522                	mv	a0,s0
80006192:	8626                	mv	a2,s1
80006194:	86ca                	mv	a3,s2
80006196:	40b2                	lw	ra,12(sp)
80006198:	4422                	lw	s0,8(sp)
8000619a:	4492                	lw	s1,4(sp)
8000619c:	4902                	lw	s2,0(sp)
8000619e:	0141                	addi	sp,sp,16
800061a0:	a009                	j	800061a2 <vfprintf_l>

Disassembly of section .text.libc.vfprintf_l:

800061a2 <vfprintf_l>:
800061a2:	5c2032ef          	jal	t0,80009764 <__riscv_save_10>
800061a6:	7179                	addi	sp,sp,-48
800061a8:	1080                	addi	s0,sp,96
800061aa:	8936                	mv	s2,a3
800061ac:	89b2                	mv	s3,a2
800061ae:	8a2e                	mv	s4,a1
800061b0:	8aaa                	mv	s5,a0
800061b2:	560030ef          	jal	80009712 <__SEGGER_RTL_X_file_bufsize>
800061b6:	8baa                	mv	s7,a0
800061b8:	8b0a                	mv	s6,sp
800061ba:	053d                	addi	a0,a0,15
800061bc:	9941                	andi	a0,a0,-16
800061be:	40a104b3          	sub	s1,sp,a0
800061c2:	8126                	mv	sp,s1
800061c4:	fa840513          	addi	a0,s0,-88
800061c8:	02400613          	li	a2,36
800061cc:	4581                	li	a1,0
800061ce:	178040ef          	jal	8000a346 <memset>
800061d2:	80000537          	lui	a0,0x80000
800061d6:	800065b7          	lui	a1,0x80006
800061da:	20e58593          	addi	a1,a1,526 # 8000620e <__SEGGER_RTL_stream_write>
800061de:	157d                	addi	a0,a0,-1 # 7fffffff <_extram_size+0x7dffffff>
800061e0:	faa42623          	sw	a0,-84(s0)
800061e4:	fa942c23          	sw	s1,-72(s0)
800061e8:	fd742023          	sw	s7,-64(s0)
800061ec:	fd442223          	sw	s4,-60(s0)
800061f0:	fcb42423          	sw	a1,-56(s0)
800061f4:	fd542623          	sw	s5,-52(s0)
800061f8:	fa840513          	addi	a0,s0,-88
800061fc:	85ce                	mv	a1,s3
800061fe:	864a                	mv	a2,s2
80006200:	2091                	jal	80006244 <__SEGGER_RTL_vfprintf>
80006202:	815a                	mv	sp,s6
80006204:	fa040113          	addi	sp,s0,-96
80006208:	6145                	addi	sp,sp,48
8000620a:	58c0306f          	j	80009796 <__riscv_restore_8>

Disassembly of section .text.libc.__SEGGER_RTL_stream_write:

8000620e <__SEGGER_RTL_stream_write>:
8000620e:	5154                	lw	a3,36(a0)
80006210:	852e                	mv	a0,a1
80006212:	4585                	li	a1,1
80006214:	6500306f          	j	80009864 <fwrite>

Disassembly of section .text.libc.printf:

80006218 <printf>:
80006218:	7179                	addi	sp,sp,-48
8000621a:	c606                	sw	ra,12(sp)
8000621c:	82aa                	mv	t0,a0
8000621e:	d23e                	sw	a5,36(sp)
80006220:	d442                	sw	a6,40(sp)
80006222:	d646                	sw	a7,44(sp)
80006224:	01200537          	lui	a0,0x1200
80006228:	08c52503          	lw	a0,140(a0) # 120008c <stdout>
8000622c:	ca2e                	sw	a1,20(sp)
8000622e:	cc32                	sw	a2,24(sp)
80006230:	ce36                	sw	a3,28(sp)
80006232:	d03a                	sw	a4,32(sp)
80006234:	084c                	addi	a1,sp,20
80006236:	c42e                	sw	a1,8(sp)
80006238:	0850                	addi	a2,sp,20
8000623a:	8596                	mv	a1,t0
8000623c:	3f3d                	jal	8000617a <vfprintf>
8000623e:	40b2                	lw	ra,12(sp)
80006240:	6145                	addi	sp,sp,48
80006242:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_vfprintf_short_float_long:

80006244 <__SEGGER_RTL_vfprintf>:
80006244:	518032ef          	jal	t0,8000975c <__riscv_save_12>
80006248:	7119                	addi	sp,sp,-128
8000624a:	fea2                	fsw	fs0,124(sp)
8000624c:	fca6                	fsw	fs1,120(sp)
8000624e:	faca                	fsw	fs2,116(sp)
80006250:	f8ce                	fsw	fs3,112(sp)
80006252:	f6d2                	fsw	fs4,108(sp)
80006254:	f4d6                	fsw	fs5,104(sp)
80006256:	f2da                	fsw	fs6,100(sp)
80006258:	f0de                	fsw	fs7,96(sp)
8000625a:	8cae                	mv	s9,a1
8000625c:	89aa                	mv	s3,a0
8000625e:	448d                	li	s1,3
80006260:	00052023          	sw	zero,0(a0)
80006264:	4d41                	li	s10,16
80006266:	05e00c13          	li	s8,94
8000626a:	4929                	li	s2,10
8000626c:	f00009d3          	fmv.w.x	fs3,zero
80006270:	66666537          	lui	a0,0x66666
80006274:	41200437          	lui	s0,0x41200
80006278:	3f8006b7          	lui	a3,0x3f800
8000627c:	777d                	lui	a4,0xfffff
8000627e:	555557b7          	lui	a5,0x55555
80006282:	cb81aa07          	flw	fs4,-840(gp) # 80003550 <.Lmerged_single>
80006286:	f0040453          	fmv.w.x	fs0,s0
8000628a:	42c805b7          	lui	a1,0x42c80
8000628e:	f0068ad3          	fmv.w.x	fs5,a3
80006292:	51eb86b7          	lui	a3,0x51eb8
80006296:	f0058b53          	fmv.w.x	fs6,a1
8000629a:	3f0005b7          	lui	a1,0x3f000
8000629e:	f0058bd3          	fmv.w.x	fs7,a1
800062a2:	000205b7          	lui	a1,0x20
800062a6:	66750513          	addi	a0,a0,1639 # 66666667 <_extram_size+0x64666667>
800062aa:	cc2a                	sw	a0,24(sp)
800062ac:	7ff70513          	addi	a0,a4,2047 # fffff7ff <__AHB_SRAM_segment_end__+0xfdf77ff>
800062b0:	ca2a                	sw	a0,20(sp)
800062b2:	55678513          	addi	a0,a5,1366 # 55555556 <_extram_size+0x53555556>
800062b6:	c42a                	sw	a0,8(sp)
800062b8:	51f68513          	addi	a0,a3,1311 # 51eb851f <_extram_size+0x4feb851f>
800062bc:	c82a                	sw	a0,16(sp)
800062be:	02158513          	addi	a0,a1,33 # 20021 <__FLASH_segment_used_size__+0x18019>
800062c2:	ce2a                	sw	a0,28(sp)
800062c4:	04aa                	slli	s1,s1,0xa
800062c6:	d026                	sw	s1,32(sp)
800062c8:	84b2                	mv	s1,a2
800062ca:	4505                	li	a0,1
800062cc:	052e                	slli	a0,a0,0xb
800062ce:	c62a                	sw	a0,12(sp)
800062d0:	b5c18d93          	addi	s11,gp,-1188 # 800033f4 <.LJTI0_0>
800062d4:	000cc583          	lbu	a1,0(s9)
800062d8:	02500513          	li	a0,37
800062dc:	00a58863          	beq	a1,a0,800062ec <__SEGGER_RTL_vfprintf+0xa8>
800062e0:	4c0587e3          	beqz	a1,80006fae <__SEGGER_RTL_vfprintf+0xd6a>
800062e4:	0c85                	addi	s9,s9,1
800062e6:	854e                	mv	a0,s3
800062e8:	3349                	jal	8000606a <__SEGGER_RTL_putc>
800062ea:	b7ed                	j	800062d4 <__SEGGER_RTL_vfprintf+0x90>
800062ec:	4b01                	li	s6,0
800062ee:	0c8d                	addi	s9,s9,3
800062f0:	ffecc503          	lbu	a0,-2(s9)
800062f4:	fe050593          	addi	a1,a0,-32
800062f8:	00bd6b63          	bltu	s10,a1,8000630e <__SEGGER_RTL_vfprintf+0xca>
800062fc:	058a                	slli	a1,a1,0x2
800062fe:	95ee                	add	a1,a1,s11
80006300:	4190                	lw	a2,0(a1)
80006302:	08000593          	li	a1,128
80006306:	8602                	jr	a2
80006308:	04000593          	li	a1,64
8000630c:	a831                	j	80006328 <__SEGGER_RTL_vfprintf+0xe4>
8000630e:	03851163          	bne	a0,s8,80006330 <__SEGGER_RTL_vfprintf+0xec>
80006312:	6585                	lui	a1,0x1
80006314:	a811                	j	80006328 <__SEGGER_RTL_vfprintf+0xe4>
80006316:	45c1                	li	a1,16
80006318:	a801                	j	80006328 <__SEGGER_RTL_vfprintf+0xe4>
8000631a:	20000593          	li	a1,512
8000631e:	a029                	j	80006328 <__SEGGER_RTL_vfprintf+0xe4>
80006320:	65a1                	lui	a1,0x8
80006322:	a019                	j	80006328 <__SEGGER_RTL_vfprintf+0xe4>
80006324:	02000593          	li	a1,32
80006328:	00bb6b33          	or	s6,s6,a1
8000632c:	0c85                	addi	s9,s9,1
8000632e:	b7c9                	j	800062f0 <__SEGGER_RTL_vfprintf+0xac>
80006330:	fd050593          	addi	a1,a0,-48
80006334:	0ff5f593          	zext.b	a1,a1
80006338:	1cfd                	addi	s9,s9,-1
8000633a:	4625                	li	a2,9
8000633c:	04b66263          	bltu	a2,a1,80006380 <__SEGGER_RTL_vfprintf+0x13c>
80006340:	4581                	li	a1,0
80006342:	0ff57613          	zext.b	a2,a0
80006346:	000cc503          	lbu	a0,0(s9)
8000634a:	032585b3          	mul	a1,a1,s2
8000634e:	95b2                	add	a1,a1,a2
80006350:	fd058593          	addi	a1,a1,-48 # 7fd0 <__HEAPSIZE__+0x3fd0>
80006354:	fd050613          	addi	a2,a0,-48
80006358:	0ff67613          	zext.b	a2,a2
8000635c:	0c85                	addi	s9,s9,1
8000635e:	ff2662e3          	bltu	a2,s2,80006342 <__SEGGER_RTL_vfprintf+0xfe>
80006362:	a005                	j	80006382 <__SEGGER_RTL_vfprintf+0x13e>
80006364:	408c                	lw	a1,0(s1)
80006366:	0491                	addi	s1,s1,4
80006368:	fffcc503          	lbu	a0,-1(s9)
8000636c:	01b5d693          	srli	a3,a1,0x1b
80006370:	8ac1                	andi	a3,a3,16
80006372:	0166eb33          	or	s6,a3,s6
80006376:	41f5d693          	srai	a3,a1,0x1f
8000637a:	8db5                	xor	a1,a1,a3
8000637c:	8d95                	sub	a1,a1,a3
8000637e:	a011                	j	80006382 <__SEGGER_RTL_vfprintf+0x13e>
80006380:	4581                	li	a1,0
80006382:	02e00613          	li	a2,46
80006386:	00c51f63          	bne	a0,a2,800063a4 <__SEGGER_RTL_vfprintf+0x160>
8000638a:	000cc503          	lbu	a0,0(s9)
8000638e:	02a00613          	li	a2,42
80006392:	00c51b63          	bne	a0,a2,800063a8 <__SEGGER_RTL_vfprintf+0x164>
80006396:	0004aa83          	lw	s5,0(s1)
8000639a:	001cc503          	lbu	a0,1(s9)
8000639e:	0491                	addi	s1,s1,4
800063a0:	0c89                	addi	s9,s9,2
800063a2:	a825                	j	800063da <__SEGGER_RTL_vfprintf+0x196>
800063a4:	4a81                	li	s5,0
800063a6:	a099                	j	800063ec <__SEGGER_RTL_vfprintf+0x1a8>
800063a8:	fd050613          	addi	a2,a0,-48
800063ac:	0ff67613          	zext.b	a2,a2
800063b0:	0c85                	addi	s9,s9,1
800063b2:	4a81                	li	s5,0
800063b4:	46a5                	li	a3,9
800063b6:	02c6e963          	bltu	a3,a2,800063e8 <__SEGGER_RTL_vfprintf+0x1a4>
800063ba:	0ff57613          	zext.b	a2,a0
800063be:	000cc503          	lbu	a0,0(s9)
800063c2:	032a86b3          	mul	a3,s5,s2
800063c6:	9636                	add	a2,a2,a3
800063c8:	fd060a93          	addi	s5,a2,-48
800063cc:	fd050613          	addi	a2,a0,-48
800063d0:	0ff67613          	zext.b	a2,a2
800063d4:	0c85                	addi	s9,s9,1
800063d6:	ff2662e3          	bltu	a2,s2,800063ba <__SEGGER_RTL_vfprintf+0x176>
800063da:	fffac613          	not	a2,s5
800063de:	827d                	srli	a2,a2,0x1f
800063e0:	0622                	slli	a2,a2,0x8
800063e2:	00cb6b33          	or	s6,s6,a2
800063e6:	a019                	j	800063ec <__SEGGER_RTL_vfprintf+0x1a8>
800063e8:	100b6b13          	ori	s6,s6,256
800063ec:	f9850613          	addi	a2,a0,-104
800063f0:	00761693          	slli	a3,a2,0x7
800063f4:	0662                	slli	a2,a2,0x18
800063f6:	8265                	srli	a2,a2,0x19
800063f8:	8e55                	or	a2,a2,a3
800063fa:	0ff67613          	zext.b	a2,a2
800063fe:	46a5                	li	a3,9
80006400:	04c6ef63          	bltu	a3,a2,8000645e <__SEGGER_RTL_vfprintf+0x21a>
80006404:	060a                	slli	a2,a2,0x2
80006406:	ba018693          	addi	a3,gp,-1120 # 80003438 <.LJTI0_1>
8000640a:	9636                	add	a2,a2,a3
8000640c:	4210                	lw	a2,0(a2)
8000640e:	8602                	jr	a2
80006410:	000cc503          	lbu	a0,0(s9)
80006414:	0c85                	addi	s9,s9,1
80006416:	a0a1                	j	8000645e <__SEGGER_RTL_vfprintf+0x21a>
80006418:	000cc503          	lbu	a0,0(s9)
8000641c:	06c00613          	li	a2,108
80006420:	02c51863          	bne	a0,a2,80006450 <__SEGGER_RTL_vfprintf+0x20c>
80006424:	001cc503          	lbu	a0,1(s9)
80006428:	0c89                	addi	s9,s9,2
8000642a:	a005                	j	8000644a <__SEGGER_RTL_vfprintf+0x206>
8000642c:	000cc503          	lbu	a0,0(s9)
80006430:	06800613          	li	a2,104
80006434:	02c51263          	bne	a0,a2,80006458 <__SEGGER_RTL_vfprintf+0x214>
80006438:	001cc503          	lbu	a0,1(s9)
8000643c:	0c89                	addi	s9,s9,2
8000643e:	008b6b13          	ori	s6,s6,8
80006442:	a831                	j	8000645e <__SEGGER_RTL_vfprintf+0x21a>
80006444:	000cc503          	lbu	a0,0(s9)
80006448:	0c85                	addi	s9,s9,1
8000644a:	002b6b13          	ori	s6,s6,2
8000644e:	a801                	j	8000645e <__SEGGER_RTL_vfprintf+0x21a>
80006450:	0c85                	addi	s9,s9,1
80006452:	001b6b13          	ori	s6,s6,1
80006456:	a021                	j	8000645e <__SEGGER_RTL_vfprintf+0x21a>
80006458:	0c85                	addi	s9,s9,1
8000645a:	004b6b13          	ori	s6,s6,4
8000645e:	00b02633          	sgtz	a2,a1
80006462:	40c00633          	neg	a2,a2
80006466:	00b67bb3          	and	s7,a2,a1
8000646a:	04600593          	li	a1,70
8000646e:	02a5d263          	bge	a1,a0,80006492 <__SEGGER_RTL_vfprintf+0x24e>
80006472:	f9d50593          	addi	a1,a0,-99
80006476:	4655                	li	a2,21
80006478:	04b66863          	bltu	a2,a1,800064c8 <__SEGGER_RTL_vfprintf+0x284>
8000647c:	058a                	slli	a1,a1,0x2
8000647e:	bc818613          	addi	a2,gp,-1080 # 80003460 <.LJTI0_2>
80006482:	95b2                	add	a1,a1,a2
80006484:	418c                	lw	a1,0(a1)
80006486:	8582                	jr	a1
80006488:	d402                	sw	zero,40(sp)
8000648a:	6591                	lui	a1,0x4
8000648c:	00bb6a33          	or	s4,s6,a1
80006490:	a231                	j	8000659c <__SEGGER_RTL_vfprintf+0x358>
80006492:	04400593          	li	a1,68
80006496:	02a5d263          	bge	a1,a0,800064ba <__SEGGER_RTL_vfprintf+0x276>
8000649a:	04500593          	li	a1,69
8000649e:	04b50863          	beq	a0,a1,800064ee <__SEGGER_RTL_vfprintf+0x2aa>
800064a2:	04600593          	li	a1,70
800064a6:	e2b517e3          	bne	a0,a1,800062d4 <__SEGGER_RTL_vfprintf+0x90>
800064aa:	6509                	lui	a0,0x2
800064ac:	00ab6b33          	or	s6,s6,a0
800064b0:	85a6                	mv	a1,s1
800064b2:	5502                	lw	a0,32(sp)
800064b4:	c0050513          	addi	a0,a0,-1024 # 1c00 <__NOR_CFG_OPTION_segment_size__+0x1000>
800064b8:	accd                	j	800067aa <__SEGGER_RTL_vfprintf+0x566>
800064ba:	02500593          	li	a1,37
800064be:	58b51e63          	bne	a0,a1,80006a5a <__SEGGER_RTL_vfprintf+0x816>
800064c2:	02500593          	li	a1,37
800064c6:	b505                	j	800062e6 <__SEGGER_RTL_vfprintf+0xa2>
800064c8:	04700593          	li	a1,71
800064cc:	2cb50a63          	beq	a0,a1,800067a0 <__SEGGER_RTL_vfprintf+0x55c>
800064d0:	05800593          	li	a1,88
800064d4:	e0b510e3          	bne	a0,a1,800062d4 <__SEGGER_RTL_vfprintf+0x90>
800064d8:	6589                	lui	a1,0x2
800064da:	00bb6b33          	or	s6,s6,a1
800064de:	07800593          	li	a1,120
800064e2:	08b50f63          	beq	a0,a1,80006580 <__SEGGER_RTL_vfprintf+0x33c>
800064e6:	658d                	lui	a1,0x3
800064e8:	05858593          	addi	a1,a1,88 # 3058 <__BOOT_HEADER_segment_size__+0x1058>
800064ec:	a869                	j	80006586 <__SEGGER_RTL_vfprintf+0x342>
800064ee:	6509                	lui	a0,0x2
800064f0:	00ab6b33          	or	s6,s6,a0
800064f4:	85a6                	mv	a1,s1
800064f6:	400b6493          	ori	s1,s6,1024
800064fa:	ac55                	j	800067ae <__SEGGER_RTL_vfprintf+0x56a>
800064fc:	100b7593          	andi	a1,s6,256
80006500:	c199                	beqz	a1,80006506 <__SEGGER_RTL_vfprintf+0x2c2>
80006502:	dffb7b13          	andi	s6,s6,-513
80006506:	d402                	sw	zero,40(sp)
80006508:	8a5a                	mv	s4,s6
8000650a:	a849                	j	8000659c <__SEGGER_RTL_vfprintf+0x358>
8000650c:	d25e                	sw	s7,36(sp)
8000650e:	4b81                	li	s7,0
80006510:	0004ac03          	lw	s8,0(s1)
80006514:	0491                	addi	s1,s1,4
80006516:	018b1593          	slli	a1,s6,0x18
8000651a:	85fd                	srai	a1,a1,0x1f
8000651c:	0235f593          	andi	a1,a1,35
80006520:	d42e                	sw	a1,40(sp)
80006522:	100b6a13          	ori	s4,s6,256
80006526:	4aa1                	li	s5,8
80006528:	ac31                	j	80006744 <__SEGGER_RTL_vfprintf+0x500>
8000652a:	8aa6                	mv	s5,s1
8000652c:	0004c483          	lbu	s1,0(s1)
80006530:	0a91                	addi	s5,s5,4
80006532:	fffb8a13          	addi	s4,s7,-1
80006536:	854e                	mv	a0,s3
80006538:	85da                	mv	a1,s6
8000653a:	8652                	mv	a2,s4
8000653c:	3115                	jal	80006160 <__SEGGER_RTL_pre_padding>
8000653e:	854e                	mv	a0,s3
80006540:	85a6                	mv	a1,s1
80006542:	3625                	jal	8000606a <__SEGGER_RTL_putc>
80006544:	84d6                	mv	s1,s5
80006546:	aebd                	j	800068c4 <__SEGGER_RTL_vfprintf+0x680>
80006548:	4088                	lw	a0,0(s1)
8000654a:	008b7593          	andi	a1,s6,8
8000654e:	50059963          	bnez	a1,80006a60 <__SEGGER_RTL_vfprintf+0x81c>
80006552:	0009a583          	lw	a1,0(s3)
80006556:	002b7413          	andi	s0,s6,2
8000655a:	54041863          	bnez	s0,80006aaa <__SEGGER_RTL_vfprintf+0x866>
8000655e:	c10c                	sw	a1,0(a0)
80006560:	ab81                	j	80006ab0 <__SEGGER_RTL_vfprintf+0x86c>
80006562:	4088                	lw	a0,0(s1)
80006564:	0491                	addi	s1,s1,4
80006566:	ae01                	j	80006876 <__SEGGER_RTL_vfprintf+0x632>
80006568:	100b7593          	andi	a1,s6,256
8000656c:	8a5a                	mv	s4,s6
8000656e:	c199                	beqz	a1,80006574 <__SEGGER_RTL_vfprintf+0x330>
80006570:	dffb7a13          	andi	s4,s6,-513
80006574:	0b62                	slli	s6,s6,0x18
80006576:	405b5593          	srai	a1,s6,0x5
8000657a:	81f9                	srli	a1,a1,0x1e
8000657c:	0592                	slli	a1,a1,0x4
8000657e:	a831                	j	8000659a <__SEGGER_RTL_vfprintf+0x356>
80006580:	658d                	lui	a1,0x3
80006582:	07858593          	addi	a1,a1,120 # 3078 <__BOOT_HEADER_segment_size__+0x1078>
80006586:	100b7613          	andi	a2,s6,256
8000658a:	8a5a                	mv	s4,s6
8000658c:	c219                	beqz	a2,80006592 <__SEGGER_RTL_vfprintf+0x34e>
8000658e:	dffb7a13          	andi	s4,s6,-513
80006592:	0b62                	slli	s6,s6,0x18
80006594:	41fb5613          	srai	a2,s6,0x1f
80006598:	8df1                	and	a1,a1,a2
8000659a:	d42e                	sw	a1,40(sp)
8000659c:	002a7613          	andi	a2,s4,2
800065a0:	011a1693          	slli	a3,s4,0x11
800065a4:	004a7593          	andi	a1,s4,4
800065a8:	d25e                	sw	s7,36(sp)
800065aa:	0006c663          	bltz	a3,800065b6 <__SEGGER_RTL_vfprintf+0x372>
800065ae:	e20d                	bnez	a2,800065d0 <__SEGGER_RTL_vfprintf+0x38c>
800065b0:	00448693          	addi	a3,s1,4
800065b4:	a02d                	j	800065de <__SEGGER_RTL_vfprintf+0x39a>
800065b6:	e229                	bnez	a2,800065f8 <__SEGGER_RTL_vfprintf+0x3b4>
800065b8:	0004ac03          	lw	s8,0(s1)
800065bc:	00448693          	addi	a3,s1,4
800065c0:	41fc5b93          	srai	s7,s8,0x1f
800065c4:	c5a1                	beqz	a1,8000660c <__SEGGER_RTL_vfprintf+0x3c8>
800065c6:	010c1593          	slli	a1,s8,0x10
800065ca:	4105dc13          	srai	s8,a1,0x10
800065ce:	a0b1                	j	8000661a <__SEGGER_RTL_vfprintf+0x3d6>
800065d0:	00748613          	addi	a2,s1,7
800065d4:	ff867493          	andi	s1,a2,-8
800065d8:	40d0                	lw	a2,4(s1)
800065da:	00848693          	addi	a3,s1,8
800065de:	0004ac03          	lw	s8,0(s1)
800065e2:	e9a9                	bnez	a1,80006634 <__SEGGER_RTL_vfprintf+0x3f0>
800065e4:	008a7593          	andi	a1,s4,8
800065e8:	c199                	beqz	a1,800065ee <__SEGGER_RTL_vfprintf+0x3aa>
800065ea:	0ffc7c13          	zext.b	s8,s8
800065ee:	818d                	srli	a1,a1,0x3
800065f0:	15fd                	addi	a1,a1,-1
800065f2:	00c5fbb3          	and	s7,a1,a2
800065f6:	a095                	j	8000665a <__SEGGER_RTL_vfprintf+0x416>
800065f8:	00748613          	addi	a2,s1,7
800065fc:	9a61                	andi	a2,a2,-8
800065fe:	00062c03          	lw	s8,0(a2)
80006602:	00462b83          	lw	s7,4(a2)
80006606:	00860693          	addi	a3,a2,8
8000660a:	fdd5                	bnez	a1,800065c6 <__SEGGER_RTL_vfprintf+0x382>
8000660c:	008a7593          	andi	a1,s4,8
80006610:	c599                	beqz	a1,8000661e <__SEGGER_RTL_vfprintf+0x3da>
80006612:	018c1593          	slli	a1,s8,0x18
80006616:	4185dc13          	srai	s8,a1,0x18
8000661a:	41f5db93          	srai	s7,a1,0x1f
8000661e:	020bc063          	bltz	s7,8000663e <__SEGGER_RTL_vfprintf+0x3fa>
80006622:	020a7593          	andi	a1,s4,32
80006626:	e59d                	bnez	a1,80006654 <__SEGGER_RTL_vfprintf+0x410>
80006628:	040a7593          	andi	a1,s4,64
8000662c:	c59d                	beqz	a1,8000665a <__SEGGER_RTL_vfprintf+0x416>
8000662e:	02000593          	li	a1,32
80006632:	a01d                	j	80006658 <__SEGGER_RTL_vfprintf+0x414>
80006634:	4b81                	li	s7,0
80006636:	0c42                	slli	s8,s8,0x10
80006638:	010c5c13          	srli	s8,s8,0x10
8000663c:	a839                	j	8000665a <__SEGGER_RTL_vfprintf+0x416>
8000663e:	018035b3          	snez	a1,s8
80006642:	41800c33          	neg	s8,s8
80006646:	41700633          	neg	a2,s7
8000664a:	40b60bb3          	sub	s7,a2,a1
8000664e:	02d00593          	li	a1,45
80006652:	a019                	j	80006658 <__SEGGER_RTL_vfprintf+0x414>
80006654:	02b00593          	li	a1,43
80006658:	d42e                	sw	a1,40(sp)
8000665a:	100a7593          	andi	a1,s4,256
8000665e:	c199                	beqz	a1,80006664 <__SEGGER_RTL_vfprintf+0x420>
80006660:	dffa7a13          	andi	s4,s4,-513
80006664:	100a7593          	andi	a1,s4,256
80006668:	e191                	bnez	a1,8000666c <__SEGGER_RTL_vfprintf+0x428>
8000666a:	4a85                	li	s5,1
8000666c:	f9c50593          	addi	a1,a0,-100 # 1f9c <__NOR_CFG_OPTION_segment_size__+0x139c>
80006670:	4651                	li	a2,20
80006672:	0cb66463          	bltu	a2,a1,8000673a <__SEGGER_RTL_vfprintf+0x4f6>
80006676:	4672                	lw	a2,28(sp)
80006678:	00b65633          	srl	a2,a2,a1
8000667c:	8a05                	andi	a2,a2,1
8000667e:	ea31                	bnez	a2,800066d2 <__SEGGER_RTL_vfprintf+0x48e>
80006680:	00101637          	lui	a2,0x101
80006684:	00b65633          	srl	a2,a2,a1
80006688:	8a05                	andi	a2,a2,1
8000668a:	ee45                	bnez	a2,80006742 <__SEGGER_RTL_vfprintf+0x4fe>
8000668c:	462d                	li	a2,11
8000668e:	0ac59663          	bne	a1,a2,8000673a <__SEGGER_RTL_vfprintf+0x4f6>
80006692:	8736                	mv	a4,a3
80006694:	4b01                	li	s6,0
80006696:	017c6533          	or	a0,s8,s7
8000669a:	c915                	beqz	a0,800066ce <__SEGGER_RTL_vfprintf+0x48a>
8000669c:	003c5513          	srli	a0,s8,0x3
800066a0:	01db9593          	slli	a1,s7,0x1d
800066a4:	8dc9                	or	a1,a1,a0
800066a6:	04610513          	addi	a0,sp,70
800066aa:	007c7613          	andi	a2,s8,7
800066ae:	8c2e                	mv	s8,a1
800066b0:	0b05                	addi	s6,s6,1
800066b2:	003bdb93          	srli	s7,s7,0x3
800066b6:	818d                	srli	a1,a1,0x3
800066b8:	03060613          	addi	a2,a2,48 # 101030 <__AXI_SRAM_segment_size__+0x81030>
800066bc:	017c66b3          	or	a3,s8,s7
800066c0:	00c50023          	sb	a2,0(a0)
800066c4:	01db9613          	slli	a2,s7,0x1d
800066c8:	8dd1                	or	a1,a1,a2
800066ca:	0505                	addi	a0,a0,1
800066cc:	fef9                	bnez	a3,800066aa <__SEGGER_RTL_vfprintf+0x466>
800066ce:	d63a                	sw	a4,44(sp)
800066d0:	ac95                	j	80006944 <__SEGGER_RTL_vfprintf+0x700>
800066d2:	d636                	sw	a3,44(sp)
800066d4:	017c6533          	or	a0,s8,s7
800066d8:	c171                	beqz	a0,8000679c <__SEGGER_RTL_vfprintf+0x558>
800066da:	4b01                	li	s6,0
800066dc:	6521                	lui	a0,0x8
800066de:	00aa74b3          	and	s1,s4,a0
800066e2:	c085                	beqz	s1,80006702 <__SEGGER_RTL_vfprintf+0x4be>
800066e4:	003b7513          	andi	a0,s6,3
800066e8:	458d                	li	a1,3
800066ea:	00b51c63          	bne	a0,a1,80006702 <__SEGGER_RTL_vfprintf+0x4be>
800066ee:	04610413          	addi	s0,sp,70
800066f2:	01640533          	add	a0,s0,s6
800066f6:	02c00593          	li	a1,44
800066fa:	00b50023          	sb	a1,0(a0) # 8000 <__AHB_SRAM_segment_size__>
800066fe:	0b05                	addi	s6,s6,1
80006700:	a019                	j	80006706 <__SEGGER_RTL_vfprintf+0x4c2>
80006702:	04610413          	addi	s0,sp,70
80006706:	4629                	li	a2,10
80006708:	8562                	mv	a0,s8
8000670a:	85de                	mv	a1,s7
8000670c:	4681                	li	a3,0
8000670e:	34c030ef          	jal	80009a5a <__udivdi3>
80006712:	001bb613          	seqz	a2,s7
80006716:	032506b3          	mul	a3,a0,s2
8000671a:	01640733          	add	a4,s0,s6
8000671e:	40dc06b3          	sub	a3,s8,a3
80006722:	00ac3793          	sltiu	a5,s8,10
80006726:	8e7d                	and	a2,a2,a5
80006728:	0306e693          	ori	a3,a3,48
8000672c:	00d70023          	sb	a3,0(a4)
80006730:	0b05                	addi	s6,s6,1
80006732:	8c2a                	mv	s8,a0
80006734:	8bae                	mv	s7,a1
80006736:	d655                	beqz	a2,800066e2 <__SEGGER_RTL_vfprintf+0x49e>
80006738:	a431                	j	80006944 <__SEGGER_RTL_vfprintf+0x700>
8000673a:	05800593          	li	a1,88
8000673e:	20b51163          	bne	a0,a1,80006940 <__SEGGER_RTL_vfprintf+0x6fc>
80006742:	84b6                	mv	s1,a3
80006744:	017c6533          	or	a0,s8,s7
80006748:	d626                	sw	s1,44(sp)
8000674a:	c929                	beqz	a0,8000679c <__SEGGER_RTL_vfprintf+0x558>
8000674c:	012a1593          	slli	a1,s4,0x12
80006750:	8000a537          	lui	a0,0x8000a
80006754:	61c50513          	addi	a0,a0,1564 # 8000a61c <__SEGGER_RTL_hex_lc>
80006758:	0005d663          	bgez	a1,80006764 <__SEGGER_RTL_vfprintf+0x520>
8000675c:	8000a537          	lui	a0,0x8000a
80006760:	60c50513          	addi	a0,a0,1548 # 8000a60c <__SEGGER_RTL_hex_uc>
80006764:	4b01                	li	s6,0
80006766:	004c5593          	srli	a1,s8,0x4
8000676a:	01cb9613          	slli	a2,s7,0x1c
8000676e:	8e4d                	or	a2,a2,a1
80006770:	04610593          	addi	a1,sp,70
80006774:	00fc7693          	andi	a3,s8,15
80006778:	8c32                	mv	s8,a2
8000677a:	004bdb93          	srli	s7,s7,0x4
8000677e:	8211                	srli	a2,a2,0x4
80006780:	96aa                	add	a3,a3,a0
80006782:	017c6733          	or	a4,s8,s7
80006786:	0006c683          	lbu	a3,0(a3)
8000678a:	01cb9793          	slli	a5,s7,0x1c
8000678e:	8e5d                	or	a2,a2,a5
80006790:	0b05                	addi	s6,s6,1
80006792:	00d58023          	sb	a3,0(a1)
80006796:	0585                	addi	a1,a1,1
80006798:	ff71                	bnez	a4,80006774 <__SEGGER_RTL_vfprintf+0x530>
8000679a:	a26d                	j	80006944 <__SEGGER_RTL_vfprintf+0x700>
8000679c:	4b01                	li	s6,0
8000679e:	a25d                	j	80006944 <__SEGGER_RTL_vfprintf+0x700>
800067a0:	6509                	lui	a0,0x2
800067a2:	00ab6b33          	or	s6,s6,a0
800067a6:	85a6                	mv	a1,s1
800067a8:	5502                	lw	a0,32(sp)
800067aa:	00ab64b3          	or	s1,s6,a0
800067ae:	0024f513          	andi	a0,s1,2
800067b2:	ed11                	bnez	a0,800067ce <__SEGGER_RTL_vfprintf+0x58a>
800067b4:	00758513          	addi	a0,a1,7
800067b8:	ff857613          	andi	a2,a0,-8
800067bc:	4208                	lw	a0,0(a2)
800067be:	424c                	lw	a1,4(a2)
800067c0:	0621                	addi	a2,a2,8
800067c2:	d632                	sw	a2,44(sp)
800067c4:	d04ff0ef          	jal	80005cc8 <__truncdfsf2>
800067c8:	20a504d3          	fmv.s	fs1,fa0
800067cc:	a015                	j	800067f0 <__SEGGER_RTL_vfprintf+0x5ac>
800067ce:	842e                	mv	s0,a1
800067d0:	4188                	lw	a0,0(a1)
800067d2:	410c                	lw	a1,0(a0)
800067d4:	4150                	lw	a2,4(a0)
800067d6:	4514                	lw	a3,8(a0)
800067d8:	4558                	lw	a4,12(a0)
800067da:	0411                	addi	s0,s0,4 # 41200004 <_extram_size+0x3f200004>
800067dc:	1808                	addi	a0,sp,48
800067de:	d82e                	sw	a1,48(sp)
800067e0:	da32                	sw	a2,52(sp)
800067e2:	dc36                	sw	a3,56(sp)
800067e4:	de3a                	sw	a4,60(sp)
800067e6:	18e030ef          	jal	80009974 <__trunctfsf2>
800067ea:	20a504d3          	fmv.s	fs1,fa0
800067ee:	d622                	sw	s0,44(sp)
800067f0:	1004f513          	andi	a0,s1,256
800067f4:	e111                	bnez	a0,800067f8 <__SEGGER_RTL_vfprintf+0x5b4>
800067f6:	4a99                	li	s5,6
800067f8:	000a9863          	bnez	s5,80006808 <__SEGGER_RTL_vfprintf+0x5c4>
800067fc:	5582                	lw	a1,32(sp)
800067fe:	00b4f533          	and	a0,s1,a1
80006802:	8d2d                	xor	a0,a0,a1
80006804:	00153a93          	seqz	s5,a0
80006808:	20948553          	fmv.s	fa0,fs1
8000680c:	d5cff0ef          	jal	80005d68 <__SEGGER_RTL_float32_isinf>
80006810:	cd11                	beqz	a0,8000682c <__SEGGER_RTL_vfprintf+0x5e8>
80006812:	a1349553          	flt.s	a0,fs1,fs3
80006816:	6589                	lui	a1,0x2
80006818:	8de5                	and	a1,a1,s1
8000681a:	c91d                	beqz	a0,80006850 <__SEGGER_RTL_vfprintf+0x60c>
8000681c:	8000a537          	lui	a0,0x8000a
80006820:	57950513          	addi	a0,a0,1401 # 8000a579 <.L.str.2>
80006824:	c5b1                	beqz	a1,80006870 <__SEGGER_RTL_vfprintf+0x62c>
80006826:	1ef18513          	addi	a0,gp,495 # 80003a87 <.L.str.1>
8000682a:	a099                	j	80006870 <__SEGGER_RTL_vfprintf+0x62c>
8000682c:	20948553          	fmv.s	fa0,fs1
80006830:	d2eff0ef          	jal	80005d5e <__SEGGER_RTL_float32_isnan>
80006834:	c155                	beqz	a0,800068d8 <__SEGGER_RTL_vfprintf+0x694>
80006836:	01249593          	slli	a1,s1,0x12
8000683a:	8000a537          	lui	a0,0x8000a
8000683e:	63050513          	addi	a0,a0,1584 # 8000a630 <.L.str.6>
80006842:	0205d763          	bgez	a1,80006870 <__SEGGER_RTL_vfprintf+0x62c>
80006846:	8000a537          	lui	a0,0x8000a
8000684a:	62c50513          	addi	a0,a0,1580 # 8000a62c <.L.str.5>
8000684e:	a00d                	j	80006870 <__SEGGER_RTL_vfprintf+0x62c>
80006850:	c591                	beqz	a1,8000685c <__SEGGER_RTL_vfprintf+0x618>
80006852:	8000a5b7          	lui	a1,0x8000a
80006856:	57e58593          	addi	a1,a1,1406 # 8000a57e <.L.str.3>
8000685a:	a029                	j	80006864 <__SEGGER_RTL_vfprintf+0x620>
8000685c:	8000a5b7          	lui	a1,0x8000a
80006860:	58358593          	addi	a1,a1,1411 # 8000a583 <.L.str.4>
80006864:	00158513          	addi	a0,a1,1
80006868:	0204f613          	andi	a2,s1,32
8000686c:	c211                	beqz	a2,80006870 <__SEGGER_RTL_vfprintf+0x62c>
8000686e:	852e                	mv	a0,a1
80006870:	eff4fb13          	andi	s6,s1,-257
80006874:	54b2                	lw	s1,44(sp)
80006876:	25918413          	addi	s0,gp,601 # 80003af1 <.L.str>
8000687a:	c111                	beqz	a0,8000687e <__SEGGER_RTL_vfprintf+0x63a>
8000687c:	842a                	mv	s0,a0
8000687e:	100b7513          	andi	a0,s6,256
80006882:	e509                	bnez	a0,8000688c <__SEGGER_RTL_vfprintf+0x648>
80006884:	8522                	mv	a0,s0
80006886:	329030ef          	jal	8000a3ae <strlen>
8000688a:	a029                	j	80006894 <__SEGGER_RTL_vfprintf+0x650>
8000688c:	8522                	mv	a0,s0
8000688e:	85d6                	mv	a1,s5
80006890:	efeff0ef          	jal	80005f8e <strnlen>
80006894:	8aaa                	mv	s5,a0
80006896:	dffb7b13          	andi	s6,s6,-513
8000689a:	40ab8a33          	sub	s4,s7,a0
8000689e:	854e                	mv	a0,s3
800068a0:	85da                	mv	a1,s6
800068a2:	8652                	mv	a2,s4
800068a4:	3875                	jal	80006160 <__SEGGER_RTL_pre_padding>
800068a6:	000a8f63          	beqz	s5,800068c4 <__SEGGER_RTL_vfprintf+0x680>
800068aa:	8ba6                	mv	s7,s1
800068ac:	9aa2                	add	s5,s5,s0
800068ae:	00044583          	lbu	a1,0(s0)
800068b2:	00140493          	addi	s1,s0,1
800068b6:	854e                	mv	a0,s3
800068b8:	fb2ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
800068bc:	8426                	mv	s0,s1
800068be:	ff5498e3          	bne	s1,s5,800068ae <__SEGGER_RTL_vfprintf+0x66a>
800068c2:	84de                	mv	s1,s7
800068c4:	010b7413          	andi	s0,s6,16
800068c8:	a00406e3          	beqz	s0,800062d4 <__SEGGER_RTL_vfprintf+0x90>
800068cc:	02000593          	li	a1,32
800068d0:	854e                	mv	a0,s3
800068d2:	8652                	mv	a2,s4
800068d4:	38a1                	jal	8000612c <__SEGGER_RTL_print_padding>
800068d6:	bafd                	j	800062d4 <__SEGGER_RTL_vfprintf+0x90>
800068d8:	20948553          	fmv.s	fa0,fs1
800068dc:	c96ff0ef          	jal	80005d72 <__SEGGER_RTL_float32_isnormal>
800068e0:	21398953          	fmv.s	fs2,fs3
800068e4:	c119                	beqz	a0,800068ea <__SEGGER_RTL_vfprintf+0x6a6>
800068e6:	20948953          	fmv.s	fs2,fs1
800068ea:	21290553          	fmv.s	fa0,fs2
800068ee:	0a0030ef          	jal	8000998e <__SEGGER_RTL_float32_signbit>
800068f2:	842a                	mv	s0,a0
800068f4:	212904d3          	fmv.s	fs1,fs2
800068f8:	c119                	beqz	a0,800068fe <__SEGGER_RTL_vfprintf+0x6ba>
800068fa:	212914d3          	fneg.s	fs1,fs2
800068fe:	08e8                	addi	a0,sp,92
80006900:	20948553          	fmv.s	fa0,fs1
80006904:	c78ff0ef          	jal	80005d7c <frexpf>
80006908:	4576                	lw	a0,92(sp)
8000690a:	00151593          	slli	a1,a0,0x1
8000690e:	952e                	add	a0,a0,a1
80006910:	45e2                	lw	a1,24(sp)
80006912:	02b51533          	mulh	a0,a0,a1
80006916:	01f55593          	srli	a1,a0,0x1f
8000691a:	8509                	srai	a0,a0,0x2
8000691c:	952e                	add	a0,a0,a1
8000691e:	a13925d3          	feq.s	a1,fs2,fs3
80006922:	ceaa                	sw	a0,92(sp)
80006924:	0e059163          	bnez	a1,80006a06 <__SEGGER_RTL_vfprintf+0x7c2>
80006928:	0505                	addi	a0,a0,1
8000692a:	f02ff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
8000692e:	a0951553          	flt.s	a0,fa0,fs1
80006932:	c161                	beqz	a0,800069f2 <__SEGGER_RTL_vfprintf+0x7ae>
80006934:	4576                	lw	a0,92(sp)
80006936:	00150593          	addi	a1,a0,1
8000693a:	ceae                	sw	a1,92(sp)
8000693c:	0509                	addi	a0,a0,2
8000693e:	b7f5                	j	8000692a <__SEGGER_RTL_vfprintf+0x6e6>
80006940:	4b01                	li	s6,0
80006942:	d636                	sw	a3,44(sp)
80006944:	416a8533          	sub	a0,s5,s6
80006948:	5ba2                	lw	s7,40(sp)
8000694a:	100bb593          	sltiu	a1,s7,256
8000694e:	001bb613          	seqz	a2,s7
80006952:	15f9                	addi	a1,a1,-2
80006954:	167d                	addi	a2,a2,-1
80006956:	8df1                	and	a1,a1,a2
80006958:	00a02633          	sgtz	a2,a0
8000695c:	40c004b3          	neg	s1,a2
80006960:	8ce9                	and	s1,s1,a0
80006962:	009b0533          	add	a0,s6,s1
80006966:	5412                	lw	s0,36(sp)
80006968:	8c09                	sub	s0,s0,a0
8000696a:	200a7513          	andi	a0,s4,512
8000696e:	00b40ab3          	add	s5,s0,a1
80006972:	05e00c13          	li	s8,94
80006976:	e519                	bnez	a0,80006984 <__SEGGER_RTL_vfprintf+0x740>
80006978:	854e                	mv	a0,s3
8000697a:	85d2                	mv	a1,s4
8000697c:	8656                	mv	a2,s5
8000697e:	fe2ff0ef          	jal	80006160 <__SEGGER_RTL_pre_padding>
80006982:	4a81                	li	s5,0
80006984:	04510413          	addi	s0,sp,69
80006988:	10000513          	li	a0,256
8000698c:	00abe863          	bltu	s7,a0,8000699c <__SEGGER_RTL_vfprintf+0x758>
80006990:	008bd593          	srli	a1,s7,0x8
80006994:	854e                	mv	a0,s3
80006996:	ed4ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
8000699a:	a019                	j	800069a0 <__SEGGER_RTL_vfprintf+0x75c>
8000699c:	000b8663          	beqz	s7,800069a8 <__SEGGER_RTL_vfprintf+0x764>
800069a0:	854e                	mv	a0,s3
800069a2:	85de                	mv	a1,s7
800069a4:	ec6ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
800069a8:	854e                	mv	a0,s3
800069aa:	85d2                	mv	a1,s4
800069ac:	8656                	mv	a2,s5
800069ae:	fb2ff0ef          	jal	80006160 <__SEGGER_RTL_pre_padding>
800069b2:	03000593          	li	a1,48
800069b6:	854e                	mv	a0,s3
800069b8:	8626                	mv	a2,s1
800069ba:	f72ff0ef          	jal	8000612c <__SEGGER_RTL_print_padding>
800069be:	4b85                	li	s7,1
800069c0:	01605d63          	blez	s6,800069da <__SEGGER_RTL_vfprintf+0x796>
800069c4:	84da                	mv	s1,s6
800069c6:	01640533          	add	a0,s0,s6
800069ca:	00054583          	lbu	a1,0(a0)
800069ce:	1b7d                	addi	s6,s6,-1
800069d0:	854e                	mv	a0,s3
800069d2:	e98ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
800069d6:	fe9be7e3          	bltu	s7,s1,800069c4 <__SEGGER_RTL_vfprintf+0x780>
800069da:	010a7513          	andi	a0,s4,16
800069de:	54b2                	lw	s1,44(sp)
800069e0:	8e050ae3          	beqz	a0,800062d4 <__SEGGER_RTL_vfprintf+0x90>
800069e4:	02000593          	li	a1,32
800069e8:	854e                	mv	a0,s3
800069ea:	8656                	mv	a2,s5
800069ec:	f40ff0ef          	jal	8000612c <__SEGGER_RTL_print_padding>
800069f0:	b0d5                	j	800062d4 <__SEGGER_RTL_vfprintf+0x90>
800069f2:	4576                	lw	a0,92(sp)
800069f4:	e38ff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
800069f8:	a0a49553          	flt.s	a0,fs1,fa0
800069fc:	c509                	beqz	a0,80006a06 <__SEGGER_RTL_vfprintf+0x7c2>
800069fe:	4576                	lw	a0,92(sp)
80006a00:	157d                	addi	a0,a0,-1
80006a02:	ceaa                	sw	a0,92(sp)
80006a04:	bfc5                	j	800069f4 <__SEGGER_RTL_vfprintf+0x7b0>
80006a06:	00143513          	seqz	a0,s0
80006a0a:	157d                	addi	a0,a0,-1
80006a0c:	06057593          	andi	a1,a0,96
80006a10:	4576                	lw	a0,92(sp)
80006a12:	00b4eb33          	or	s6,s1,a1
80006a16:	5582                	lw	a1,32(sp)
80006a18:	00bb7433          	and	s0,s6,a1
80006a1c:	40000593          	li	a1,1024
80006a20:	02b40563          	beq	s0,a1,80006a4a <__SEGGER_RTL_vfprintf+0x806>
80006a24:	5582                	lw	a1,32(sp)
80006a26:	00b41763          	bne	s0,a1,80006a34 <__SEGGER_RTL_vfprintf+0x7f0>
80006a2a:	03555063          	bge	a0,s5,80006a4a <__SEGGER_RTL_vfprintf+0x806>
80006a2e:	55ed                	li	a1,-5
80006a30:	00a5dd63          	bge	a1,a0,80006a4a <__SEGGER_RTL_vfprintf+0x806>
80006a34:	400b7593          	andi	a1,s6,1024
80006a38:	080b7693          	andi	a3,s6,128
80006a3c:	d436                	sw	a3,40(sp)
80006a3e:	c9d5                	beqz	a1,80006af2 <__SEGGER_RTL_vfprintf+0x8ae>
80006a40:	45b9                	li	a1,14
80006a42:	06a5da63          	bge	a1,a0,80006ab6 <__SEGGER_RTL_vfprintf+0x872>
80006a46:	4a81                	li	s5,0
80006a48:	a06d                	j	80006af2 <__SEGGER_RTL_vfprintf+0x8ae>
80006a4a:	02600593          	li	a1,38
80006a4e:	54b2                	lw	s1,44(sp)
80006a50:	00b51d63          	bne	a0,a1,80006a6a <__SEGGER_RTL_vfprintf+0x826>
80006a54:	1944f4d3          	fdiv.s	fs1,fs1,fs4
80006a58:	a839                	j	80006a76 <__SEGGER_RTL_vfprintf+0x832>
80006a5a:	86051de3          	bnez	a0,800062d4 <__SEGGER_RTL_vfprintf+0x90>
80006a5e:	a361                	j	80006fe6 <__SEGGER_RTL_vfprintf+0xda2>
80006a60:	0009a583          	lw	a1,0(s3)
80006a64:	00b50023          	sb	a1,0(a0)
80006a68:	a0a1                	j	80006ab0 <__SEGGER_RTL_vfprintf+0x86c>
80006a6a:	40a00533          	neg	a0,a0
80006a6e:	dbeff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006a72:	10a4f4d3          	fmul.s	fs1,fs1,fa0
80006a76:	a134a553          	feq.s	a0,fs1,fs3
80006a7a:	16051363          	bnez	a0,80006be0 <__SEGGER_RTL_vfprintf+0x99c>
80006a7e:	20948553          	fmv.s	fa0,fs1
80006a82:	ae6ff0ef          	jal	80005d68 <__SEGGER_RTL_float32_isinf>
80006a86:	12050863          	beqz	a0,80006bb6 <__SEGGER_RTL_vfprintf+0x972>
80006a8a:	a1349553          	flt.s	a0,fs1,fs3
80006a8e:	6589                	lui	a1,0x2
80006a90:	00bb75b3          	and	a1,s6,a1
80006a94:	4c050f63          	beqz	a0,80006f72 <__SEGGER_RTL_vfprintf+0xd2e>
80006a98:	8000a537          	lui	a0,0x8000a
80006a9c:	57950513          	addi	a0,a0,1401 # 8000a579 <.L.str.2>
80006aa0:	4e058963          	beqz	a1,80006f92 <__SEGGER_RTL_vfprintf+0xd4e>
80006aa4:	1ef18513          	addi	a0,gp,495 # 80003a87 <.L.str.1>
80006aa8:	a1ed                	j	80006f92 <__SEGGER_RTL_vfprintf+0xd4e>
80006aaa:	c10c                	sw	a1,0(a0)
80006aac:	00052223          	sw	zero,4(a0)
80006ab0:	0491                	addi	s1,s1,4
80006ab2:	823ff06f          	j	800062d4 <__SEGGER_RTL_vfprintf+0x90>
80006ab6:	fff54593          	not	a1,a0
80006aba:	95d6                	add	a1,a1,s5
80006abc:	4641                	li	a2,16
80006abe:	8aae                	mv	s5,a1
80006ac0:	00c5c363          	blt	a1,a2,80006ac6 <__SEGGER_RTL_vfprintf+0x882>
80006ac4:	4ac1                	li	s5,16
80006ac6:	e695                	bnez	a3,80006af2 <__SEGGER_RTL_vfprintf+0x8ae>
80006ac8:	c58d                	beqz	a1,80006af2 <__SEGGER_RTL_vfprintf+0x8ae>
80006aca:	8556                	mv	a0,s5
80006acc:	d60ff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006ad0:	10a4f7d3          	fmul.s	fa5,fs1,fa0
80006ad4:	0177f553          	fadd.s	fa0,fa5,fs7
80006ad8:	70b020ef          	jal	800099e2 <floorf>
80006adc:	208405d3          	fmv.s	fa1,fs0
80006ae0:	ad8ff0ef          	jal	80005db8 <fmodf>
80006ae4:	a1352553          	feq.s	a0,fa0,fs3
80006ae8:	c501                	beqz	a0,80006af0 <__SEGGER_RTL_vfprintf+0x8ac>
80006aea:	1afd                	addi	s5,s5,-1
80006aec:	fc0a9fe3          	bnez	s5,80006aca <__SEGGER_RTL_vfprintf+0x886>
80006af0:	4576                	lw	a0,92(sp)
80006af2:	415005b3          	neg	a1,s5
80006af6:	1541                	addi	a0,a0,-16
80006af8:	00a5c363          	blt	a1,a0,80006afe <__SEGGER_RTL_vfprintf+0x8ba>
80006afc:	852e                	mv	a0,a1
80006afe:	d2eff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006b02:	557d                	li	a0,-1
80006b04:	693020ef          	jal	80009996 <ldexpf>
80006b08:	4576                	lw	a0,92(sp)
80006b0a:	00a4f4d3          	fadd.s	fs1,fs1,fa0
80006b0e:	0505                	addi	a0,a0,1
80006b10:	d1cff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006b14:	4576                	lw	a0,92(sp)
80006b16:	a09505d3          	fle.s	a1,fa0,fs1
80006b1a:	8c5e                	mv	s8,s7
80006b1c:	952e                	add	a0,a0,a1
80006b1e:	02054563          	bltz	a0,80006b48 <__SEGGER_RTL_vfprintf+0x904>
80006b22:	45c5                	li	a1,17
80006b24:	02b56663          	bltu	a0,a1,80006b50 <__SEGGER_RTL_vfprintf+0x90c>
80006b28:	ff050593          	addi	a1,a0,-16
80006b2c:	ceae                	sw	a1,92(sp)
80006b2e:	40ad0533          	sub	a0,s10,a0
80006b32:	cfaff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006b36:	10a4f553          	fmul.s	fa0,fs1,fa0
80006b3a:	56f020ef          	jal	800098a8 <__fixunssfdi>
80006b3e:	842a                	mv	s0,a0
80006b40:	84ae                	mv	s1,a1
80006b42:	213984d3          	fmv.s	fs1,fs3
80006b46:	a005                	j	80006b66 <__SEGGER_RTL_vfprintf+0x922>
80006b48:	4401                	li	s0,0
80006b4a:	4481                	li	s1,0
80006b4c:	ce82                	sw	zero,92(sp)
80006b4e:	a821                	j	80006b66 <__SEGGER_RTL_vfprintf+0x922>
80006b50:	ce82                	sw	zero,92(sp)
80006b52:	20948553          	fmv.s	fa0,fs1
80006b56:	553020ef          	jal	800098a8 <__fixunssfdi>
80006b5a:	842a                	mv	s0,a0
80006b5c:	84ae                	mv	s1,a1
80006b5e:	86aff0ef          	jal	80005bc8 <__floatundisf>
80006b62:	08a4f4d3          	fsub.s	fs1,fs1,fa0
80006b66:	4b81                	li	s7,0
80006b68:	bffb7a13          	andi	s4,s6,-1025
80006b6c:	418a8533          	sub	a0,s5,s8
80006b70:	800035b7          	lui	a1,0x80003
80006b74:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006b78:	05a1                	addi	a1,a1,8
80006b7a:	56a2                	lw	a3,40(sp)
80006b7c:	41d0                	lw	a2,4(a1)
80006b7e:	00c48563          	beq	s1,a2,80006b88 <__SEGGER_RTL_vfprintf+0x944>
80006b82:	00c4b633          	sltu	a2,s1,a2
80006b86:	a021                	j	80006b8e <__SEGGER_RTL_vfprintf+0x94a>
80006b88:	4190                	lw	a2,0(a1)
80006b8a:	00c43633          	sltu	a2,s0,a2
80006b8e:	0505                	addi	a0,a0,1
80006b90:	0b85                	addi	s7,s7,1
80006b92:	05a1                	addi	a1,a1,8
80006b94:	d665                	beqz	a2,80006b7c <__SEGGER_RTL_vfprintf+0x938>
80006b96:	45f6                	lw	a1,92(sp)
80006b98:	00dae633          	or	a2,s5,a3
80006b9c:	060b7693          	andi	a3,s6,96
80006ba0:	00163613          	seqz	a2,a2
80006ba4:	00d036b3          	snez	a3,a3
80006ba8:	fff6c693          	not	a3,a3
80006bac:	9636                	add	a2,a2,a3
80006bae:	8e0d                	sub	a2,a2,a1
80006bb0:	40a60c33          	sub	s8,a2,a0
80006bb4:	aa95                	j	80006d28 <__SEGGER_RTL_vfprintf+0xae4>
80006bb6:	4576                	lw	a0,92(sp)
80006bb8:	a09405d3          	fle.s	a1,fs0,fs1
80006bbc:	c981                	beqz	a1,80006bcc <__SEGGER_RTL_vfprintf+0x988>
80006bbe:	1884f4d3          	fdiv.s	fs1,fs1,fs0
80006bc2:	a09405d3          	fle.s	a1,fs0,fs1
80006bc6:	0505                	addi	a0,a0,1
80006bc8:	f9fd                	bnez	a1,80006bbe <__SEGGER_RTL_vfprintf+0x97a>
80006bca:	ceaa                	sw	a0,92(sp)
80006bcc:	a15495d3          	flt.s	a1,fs1,fs5
80006bd0:	c981                	beqz	a1,80006be0 <__SEGGER_RTL_vfprintf+0x99c>
80006bd2:	1084f4d3          	fmul.s	fs1,fs1,fs0
80006bd6:	a15495d3          	flt.s	a1,fs1,fs5
80006bda:	157d                	addi	a0,a0,-1
80006bdc:	f9fd                	bnez	a1,80006bd2 <__SEGGER_RTL_vfprintf+0x98e>
80006bde:	ceaa                	sw	a0,92(sp)
80006be0:	001ab513          	seqz	a0,s5
80006be4:	5582                	lw	a1,32(sp)
80006be6:	8da1                	xor	a1,a1,s0
80006be8:	0015b593          	seqz	a1,a1
80006bec:	40ba8ab3          	sub	s5,s5,a1
80006bf0:	157d                	addi	a0,a0,-1
80006bf2:	01557a33          	and	s4,a0,s5
80006bf6:	41400533          	neg	a0,s4
80006bfa:	c32ff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006bfe:	557d                	li	a0,-1
80006c00:	597020ef          	jal	80009996 <ldexpf>
80006c04:	00a4f4d3          	fadd.s	fs1,fs1,fa0
80006c08:	a0940553          	fle.s	a0,fs0,fs1
80006c0c:	c511                	beqz	a0,80006c18 <__SEGGER_RTL_vfprintf+0x9d4>
80006c0e:	4576                	lw	a0,92(sp)
80006c10:	0505                	addi	a0,a0,1
80006c12:	ceaa                	sw	a0,92(sp)
80006c14:	1884f4d3          	fdiv.s	fs1,fs1,fs0
80006c18:	060a0363          	beqz	s4,80006c7e <__SEGGER_RTL_vfprintf+0xa3a>
80006c1c:	5502                	lw	a0,32(sp)
80006c1e:	c8050513          	addi	a0,a0,-896
80006c22:	00ab7533          	and	a0,s6,a0
80006c26:	45b2                	lw	a1,12(sp)
80006c28:	04b51c63          	bne	a0,a1,80006c80 <__SEGGER_RTL_vfprintf+0xa3c>
80006c2c:	4541                	li	a0,16
80006c2e:	00aa4363          	blt	s4,a0,80006c34 <__SEGGER_RTL_vfprintf+0x9f0>
80006c32:	4a41                	li	s4,16
80006c34:	8552                	mv	a0,s4
80006c36:	bf6ff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006c3a:	10a4f553          	fmul.s	fa0,fs1,fa0
80006c3e:	46b020ef          	jal	800098a8 <__fixunssfdi>
80006c42:	84aa                	mv	s1,a0
80006c44:	8d4d                	or	a0,a0,a1
80006c46:	cd05                	beqz	a0,80006c7e <__SEGGER_RTL_vfprintf+0xa3a>
80006c48:	842e                	mv	s0,a1
80006c4a:	4629                	li	a2,10
80006c4c:	8526                	mv	a0,s1
80006c4e:	85a2                	mv	a1,s0
80006c50:	4681                	li	a3,0
80006c52:	609020ef          	jal	80009a5a <__udivdi3>
80006c56:	03258633          	mul	a2,a1,s2
80006c5a:	032536b3          	mulhu	a3,a0,s2
80006c5e:	9636                	add	a2,a2,a3
80006c60:	032506b3          	mul	a3,a0,s2
80006c64:	8c11                	sub	s0,s0,a2
80006c66:	00d4b633          	sltu	a2,s1,a3
80006c6a:	8c11                	sub	s0,s0,a2
80006c6c:	8c95                	sub	s1,s1,a3
80006c6e:	8c45                	or	s0,s0,s1
80006c70:	32041463          	bnez	s0,80006f98 <__SEGGER_RTL_vfprintf+0xd54>
80006c74:	1a7d                	addi	s4,s4,-1
80006c76:	84aa                	mv	s1,a0
80006c78:	842e                	mv	s0,a1
80006c7a:	fc0a18e3          	bnez	s4,80006c4a <__SEGGER_RTL_vfprintf+0xa06>
80006c7e:	4a81                	li	s5,0
80006c80:	080b7593          	andi	a1,s6,128
80006c84:	415b8633          	sub	a2,s7,s5
80006c88:	4576                	lw	a0,92(sp)
80006c8a:	00bae5b3          	or	a1,s5,a1
80006c8e:	00b035b3          	snez	a1,a1
80006c92:	40b605b3          	sub	a1,a2,a1
80006c96:	013b1613          	slli	a2,s6,0x13
80006c9a:	15ed                	addi	a1,a1,-5
80006c9c:	00064463          	bltz	a2,80006ca4 <__SEGGER_RTL_vfprintf+0xa60>
80006ca0:	4b85                	li	s7,1
80006ca2:	a881                	j	80006cf2 <__SEGGER_RTL_vfprintf+0xaae>
80006ca4:	4622                	lw	a2,8(sp)
80006ca6:	02c51633          	mulh	a2,a0,a2
80006caa:	01f65693          	srli	a3,a2,0x1f
80006cae:	9636                	add	a2,a2,a3
80006cb0:	00161693          	slli	a3,a2,0x1
80006cb4:	40c50633          	sub	a2,a0,a2
80006cb8:	8e15                	sub	a2,a2,a3
80006cba:	0609                	addi	a2,a2,2
80006cbc:	060a                	slli	a2,a2,0x2
80006cbe:	c2018693          	addi	a3,gp,-992 # 800034b8 <.LJTI0_3>
80006cc2:	9636                	add	a2,a2,a3
80006cc4:	4218                	lw	a4,0(a2)
80006cc6:	4609                	li	a2,2
80006cc8:	56fd                	li	a3,-1
80006cca:	4b85                	li	s7,1
80006ccc:	208407d3          	fmv.s	fa5,fs0
80006cd0:	8702                	jr	a4
80006cd2:	460d                	li	a2,3
80006cd4:	56f9                	li	a3,-2
80006cd6:	216b07d3          	fmv.s	fa5,fs6
80006cda:	10f4f4d3          	fmul.s	fs1,fs1,fa5
80006cde:	9536                	add	a0,a0,a3
80006ce0:	ceaa                	sw	a0,92(sp)
80006ce2:	95b6                	add	a1,a1,a3
80006ce4:	8bb2                	mv	s7,a2
80006ce6:	01502633          	sgtz	a2,s5
80006cea:	40c00633          	neg	a2,a2
80006cee:	01567ab3          	and	s5,a2,s5
80006cf2:	4652                	lw	a2,20(sp)
80006cf4:	00cb7a33          	and	s4,s6,a2
80006cf8:	060b7613          	andi	a2,s6,96
80006cfc:	00c03633          	snez	a2,a2
80006d00:	40c58433          	sub	s0,a1,a2
80006d04:	9faff0ef          	jal	80005efe <abs>
80006d08:	06452513          	slti	a0,a0,100
80006d0c:	00154513          	xori	a0,a0,1
80006d10:	40a40c33          	sub	s8,s0,a0
80006d14:	20948553          	fmv.s	fa0,fs1
80006d18:	391020ef          	jal	800098a8 <__fixunssfdi>
80006d1c:	842a                	mv	s0,a0
80006d1e:	84ae                	mv	s1,a1
80006d20:	ea9fe0ef          	jal	80005bc8 <__floatundisf>
80006d24:	08a4f4d3          	fsub.s	fs1,fs1,fa0
80006d28:	01802533          	sgtz	a0,s8
80006d2c:	40a00533          	neg	a0,a0
80006d30:	210a7593          	andi	a1,s4,528
80006d34:	01857b33          	and	s6,a0,s8
80006d38:	e999                	bnez	a1,80006d4e <__SEGGER_RTL_vfprintf+0xb0a>
80006d3a:	01805a63          	blez	s8,80006d4e <__SEGGER_RTL_vfprintf+0xb0a>
80006d3e:	1b7d                	addi	s6,s6,-1
80006d40:	02000593          	li	a1,32
80006d44:	854e                	mv	a0,s3
80006d46:	b24ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006d4a:	fe0b1ae3          	bnez	s6,80006d3e <__SEGGER_RTL_vfprintf+0xafa>
80006d4e:	05e00c13          	li	s8,94
80006d52:	020a7593          	andi	a1,s4,32
80006d56:	040a7513          	andi	a0,s4,64
80006d5a:	e589                	bnez	a1,80006d64 <__SEGGER_RTL_vfprintf+0xb20>
80006d5c:	cd09                	beqz	a0,80006d76 <__SEGGER_RTL_vfprintf+0xb32>
80006d5e:	02000593          	li	a1,32
80006d62:	a039                	j	80006d70 <__SEGGER_RTL_vfprintf+0xb2c>
80006d64:	c501                	beqz	a0,80006d6c <__SEGGER_RTL_vfprintf+0xb28>
80006d66:	02d00593          	li	a1,45
80006d6a:	a019                	j	80006d70 <__SEGGER_RTL_vfprintf+0xb2c>
80006d6c:	02b00593          	li	a1,43
80006d70:	854e                	mv	a0,s3
80006d72:	af8ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006d76:	010a7513          	andi	a0,s4,16
80006d7a:	e919                	bnez	a0,80006d90 <__SEGGER_RTL_vfprintf+0xb4c>
80006d7c:	000b0a63          	beqz	s6,80006d90 <__SEGGER_RTL_vfprintf+0xb4c>
80006d80:	1b7d                	addi	s6,s6,-1
80006d82:	03000593          	li	a1,48
80006d86:	854e                	mv	a0,s3
80006d88:	ae2ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006d8c:	fe0b1ae3          	bnez	s6,80006d80 <__SEGGER_RTL_vfprintf+0xb3c>
80006d90:	1bfd                	addi	s7,s7,-1
80006d92:	003b9513          	slli	a0,s7,0x3
80006d96:	800035b7          	lui	a1,0x80003
80006d9a:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006d9e:	95aa                	add	a1,a1,a0
80006da0:	41c8                	lw	a0,4(a1)
80006da2:	418c                	lw	a1,0(a1)
80006da4:	02a48863          	beq	s1,a0,80006dd4 <__SEGGER_RTL_vfprintf+0xb90>
80006da8:	00a4b633          	sltu	a2,s1,a0
80006dac:	e61d                	bnez	a2,80006dda <__SEGGER_RTL_vfprintf+0xb96>
80006dae:	03000613          	li	a2,48
80006db2:	00b436b3          	sltu	a3,s0,a1
80006db6:	8c89                	sub	s1,s1,a0
80006db8:	8c95                	sub	s1,s1,a3
80006dba:	8c0d                	sub	s0,s0,a1
80006dbc:	00a48563          	beq	s1,a0,80006dc6 <__SEGGER_RTL_vfprintf+0xb82>
80006dc0:	00a4b6b3          	sltu	a3,s1,a0
80006dc4:	a019                	j	80006dca <__SEGGER_RTL_vfprintf+0xb86>
80006dc6:	00b436b3          	sltu	a3,s0,a1
80006dca:	0605                	addi	a2,a2,1
80006dcc:	d2fd                	beqz	a3,80006db2 <__SEGGER_RTL_vfprintf+0xb6e>
80006dce:	0ff67593          	zext.b	a1,a2
80006dd2:	a031                	j	80006dde <__SEGGER_RTL_vfprintf+0xb9a>
80006dd4:	00b43633          	sltu	a2,s0,a1
80006dd8:	da79                	beqz	a2,80006dae <__SEGGER_RTL_vfprintf+0xb6a>
80006dda:	03000593          	li	a1,48
80006dde:	854e                	mv	a0,s3
80006de0:	a8aff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006de4:	fa0b96e3          	bnez	s7,80006d90 <__SEGGER_RTL_vfprintf+0xb4c>
80006de8:	5502                	lw	a0,32(sp)
80006dea:	c0050513          	addi	a0,a0,-1024
80006dee:	00aa7433          	and	s0,s4,a0
80006df2:	cc01                	beqz	s0,80006e0a <__SEGGER_RTL_vfprintf+0xbc6>
80006df4:	4576                	lw	a0,92(sp)
80006df6:	00a05a63          	blez	a0,80006e0a <__SEGGER_RTL_vfprintf+0xbc6>
80006dfa:	157d                	addi	a0,a0,-1
80006dfc:	ceaa                	sw	a0,92(sp)
80006dfe:	03000593          	li	a1,48
80006e02:	854e                	mv	a0,s3
80006e04:	a66ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006e08:	b7f5                	j	80006df4 <__SEGGER_RTL_vfprintf+0xbb0>
80006e0a:	080a7513          	andi	a0,s4,128
80006e0e:	00aae533          	or	a0,s5,a0
80006e12:	54b2                	lw	s1,44(sp)
80006e14:	cd55                	beqz	a0,80006ed0 <__SEGGER_RTL_vfprintf+0xc8c>
80006e16:	02e00593          	li	a1,46
80006e1a:	854e                	mv	a0,s3
80006e1c:	a4eff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006e20:	45c1                	li	a1,16
80006e22:	8556                	mv	a0,s5
80006e24:	00bac363          	blt	s5,a1,80006e2a <__SEGGER_RTL_vfprintf+0xbe6>
80006e28:	4541                	li	a0,16
80006e2a:	00a025b3          	sgtz	a1,a0
80006e2e:	4676                	lw	a2,92(sp)
80006e30:	40b005b3          	neg	a1,a1
80006e34:	00a5fbb3          	and	s7,a1,a0
80006e38:	00143513          	seqz	a0,s0
80006e3c:	157d                	addi	a0,a0,-1
80006e3e:	8d71                	and	a0,a0,a2
80006e40:	40ab8533          	sub	a0,s7,a0
80006e44:	9e8ff0ef          	jal	8000602c <__SEGGER_RTL_pow10f>
80006e48:	07505563          	blez	s5,80006eb2 <__SEGGER_RTL_vfprintf+0xc6e>
80006e4c:	10a4f553          	fmul.s	fa0,fs1,fa0
80006e50:	259020ef          	jal	800098a8 <__fixunssfdi>
80006e54:	842a                	mv	s0,a0
80006e56:	84ae                	mv	s1,a1
80006e58:	8c5e                	mv	s8,s7
80006e5a:	1c7d                	addi	s8,s8,-1
80006e5c:	003c1513          	slli	a0,s8,0x3
80006e60:	800035b7          	lui	a1,0x80003
80006e64:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006e68:	95aa                	add	a1,a1,a0
80006e6a:	41c8                	lw	a0,4(a1)
80006e6c:	418c                	lw	a1,0(a1)
80006e6e:	02a48863          	beq	s1,a0,80006e9e <__SEGGER_RTL_vfprintf+0xc5a>
80006e72:	00a4b633          	sltu	a2,s1,a0
80006e76:	e61d                	bnez	a2,80006ea4 <__SEGGER_RTL_vfprintf+0xc60>
80006e78:	03000613          	li	a2,48
80006e7c:	00b436b3          	sltu	a3,s0,a1
80006e80:	8c89                	sub	s1,s1,a0
80006e82:	8c95                	sub	s1,s1,a3
80006e84:	8c0d                	sub	s0,s0,a1
80006e86:	00a48563          	beq	s1,a0,80006e90 <__SEGGER_RTL_vfprintf+0xc4c>
80006e8a:	00a4b6b3          	sltu	a3,s1,a0
80006e8e:	a019                	j	80006e94 <__SEGGER_RTL_vfprintf+0xc50>
80006e90:	00b436b3          	sltu	a3,s0,a1
80006e94:	0605                	addi	a2,a2,1
80006e96:	d2fd                	beqz	a3,80006e7c <__SEGGER_RTL_vfprintf+0xc38>
80006e98:	0ff67593          	zext.b	a1,a2
80006e9c:	a031                	j	80006ea8 <__SEGGER_RTL_vfprintf+0xc64>
80006e9e:	00b43633          	sltu	a2,s0,a1
80006ea2:	da79                	beqz	a2,80006e78 <__SEGGER_RTL_vfprintf+0xc34>
80006ea4:	03000593          	li	a1,48
80006ea8:	854e                	mv	a0,s3
80006eaa:	9c0ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006eae:	fa0c16e3          	bnez	s8,80006e5a <__SEGGER_RTL_vfprintf+0xc16>
80006eb2:	417a8533          	sub	a0,s5,s7
80006eb6:	05e00c13          	li	s8,94
80006eba:	54b2                	lw	s1,44(sp)
80006ebc:	c911                	beqz	a0,80006ed0 <__SEGGER_RTL_vfprintf+0xc8c>
80006ebe:	415b8433          	sub	s0,s7,s5
80006ec2:	03000593          	li	a1,48
80006ec6:	854e                	mv	a0,s3
80006ec8:	9a2ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006ecc:	0405                	addi	s0,s0,1
80006ece:	f875                	bnez	s0,80006ec2 <__SEGGER_RTL_vfprintf+0xc7e>
80006ed0:	400a7513          	andi	a0,s4,1024
80006ed4:	c579                	beqz	a0,80006fa2 <__SEGGER_RTL_vfprintf+0xd5e>
80006ed6:	0a4a                	slli	s4,s4,0x12
80006ed8:	41fa5513          	srai	a0,s4,0x1f
80006edc:	9901                	andi	a0,a0,-32
80006ede:	06550593          	addi	a1,a0,101
80006ee2:	854e                	mv	a0,s3
80006ee4:	986ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006ee8:	4576                	lw	a0,92(sp)
80006eea:	00054963          	bltz	a0,80006efc <__SEGGER_RTL_vfprintf+0xcb8>
80006eee:	02b00593          	li	a1,43
80006ef2:	854e                	mv	a0,s3
80006ef4:	976ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006ef8:	4576                	lw	a0,92(sp)
80006efa:	a811                	j	80006f0e <__SEGGER_RTL_vfprintf+0xcca>
80006efc:	02d00593          	li	a1,45
80006f00:	854e                	mv	a0,s3
80006f02:	968ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006f06:	4576                	lw	a0,92(sp)
80006f08:	40a00533          	neg	a0,a0
80006f0c:	ceaa                	sw	a0,92(sp)
80006f0e:	06400493          	li	s1,100
80006f12:	02954663          	blt	a0,s1,80006f3e <__SEGGER_RTL_vfprintf+0xcfa>
80006f16:	4442                	lw	s0,16(sp)
80006f18:	02853533          	mulhu	a0,a0,s0
80006f1c:	8115                	srli	a0,a0,0x5
80006f1e:	03050593          	addi	a1,a0,48
80006f22:	854e                	mv	a0,s3
80006f24:	946ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006f28:	4576                	lw	a0,92(sp)
80006f2a:	028515b3          	mulh	a1,a0,s0
80006f2e:	01f5d613          	srli	a2,a1,0x1f
80006f32:	8595                	srai	a1,a1,0x5
80006f34:	95b2                	add	a1,a1,a2
80006f36:	029585b3          	mul	a1,a1,s1
80006f3a:	8d0d                	sub	a0,a0,a1
80006f3c:	ceaa                	sw	a0,92(sp)
80006f3e:	54b2                	lw	s1,44(sp)
80006f40:	4462                	lw	s0,24(sp)
80006f42:	02851533          	mulh	a0,a0,s0
80006f46:	01f55593          	srli	a1,a0,0x1f
80006f4a:	8509                	srai	a0,a0,0x2
80006f4c:	952e                	add	a0,a0,a1
80006f4e:	03050593          	addi	a1,a0,48
80006f52:	854e                	mv	a0,s3
80006f54:	916ff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006f58:	4576                	lw	a0,92(sp)
80006f5a:	028515b3          	mulh	a1,a0,s0
80006f5e:	01f5d613          	srli	a2,a1,0x1f
80006f62:	8589                	srai	a1,a1,0x2
80006f64:	95b2                	add	a1,a1,a2
80006f66:	032585b3          	mul	a1,a1,s2
80006f6a:	8d0d                	sub	a0,a0,a1
80006f6c:	03050593          	addi	a1,a0,48
80006f70:	a035                	j	80006f9c <__SEGGER_RTL_vfprintf+0xd58>
80006f72:	c591                	beqz	a1,80006f7e <__SEGGER_RTL_vfprintf+0xd3a>
80006f74:	8000a5b7          	lui	a1,0x8000a
80006f78:	57e58593          	addi	a1,a1,1406 # 8000a57e <.L.str.3>
80006f7c:	a029                	j	80006f86 <__SEGGER_RTL_vfprintf+0xd42>
80006f7e:	8000a5b7          	lui	a1,0x8000a
80006f82:	58358593          	addi	a1,a1,1411 # 8000a583 <.L.str.4>
80006f86:	00158513          	addi	a0,a1,1
80006f8a:	020b7613          	andi	a2,s6,32
80006f8e:	c211                	beqz	a2,80006f92 <__SEGGER_RTL_vfprintf+0xd4e>
80006f90:	852e                	mv	a0,a1
80006f92:	effb7b13          	andi	s6,s6,-257
80006f96:	b0c5                	j	80006876 <__SEGGER_RTL_vfprintf+0x632>
80006f98:	8ad2                	mv	s5,s4
80006f9a:	b1dd                	j	80006c80 <__SEGGER_RTL_vfprintf+0xa3c>
80006f9c:	854e                	mv	a0,s3
80006f9e:	8ccff0ef          	jal	8000606a <__SEGGER_RTL_putc>
80006fa2:	b20b0963          	beqz	s6,800062d4 <__SEGGER_RTL_vfprintf+0x90>
80006fa6:	1b7d                	addi	s6,s6,-1
80006fa8:	02000593          	li	a1,32
80006fac:	bfc5                	j	80006f9c <__SEGGER_RTL_vfprintf+0xd58>
80006fae:	00c9a503          	lw	a0,12(s3)
80006fb2:	c911                	beqz	a0,80006fc6 <__SEGGER_RTL_vfprintf+0xd82>
80006fb4:	0009a583          	lw	a1,0(s3)
80006fb8:	0049a603          	lw	a2,4(s3)
80006fbc:	00c5f563          	bgeu	a1,a2,80006fc6 <__SEGGER_RTL_vfprintf+0xd82>
80006fc0:	952e                	add	a0,a0,a1
80006fc2:	00050023          	sb	zero,0(a0)
80006fc6:	854e                	mv	a0,s3
80006fc8:	942ff0ef          	jal	8000610a <__SEGGER_RTL_prin_flush>
80006fcc:	0009a503          	lw	a0,0(s3)
80006fd0:	7476                	flw	fs0,124(sp)
80006fd2:	74e6                	flw	fs1,120(sp)
80006fd4:	7956                	flw	fs2,116(sp)
80006fd6:	79c6                	flw	fs3,112(sp)
80006fd8:	7a36                	flw	fs4,108(sp)
80006fda:	7aa6                	flw	fs5,104(sp)
80006fdc:	7b16                	flw	fs6,100(sp)
80006fde:	7b86                	flw	fs7,96(sp)
80006fe0:	6109                	addi	sp,sp,128
80006fe2:	7aa0206f          	j	8000978c <__riscv_restore_12>
80006fe6:	854e                	mv	a0,s3
80006fe8:	922ff0ef          	jal	8000610a <__SEGGER_RTL_prin_flush>
80006fec:	557d                	li	a0,-1
80006fee:	b7cd                	j	80006fd0 <__SEGGER_RTL_vfprintf+0xd8c>

Disassembly of section .segger.init.__SEGGER_init_heap:

80006ff0 <__SEGGER_init_heap>:
80006ff0:	00200537          	lui	a0,0x200
80006ff4:	24850513          	addi	a0,a0,584 # 200248 <__heap_start__>

80006ff8 <.Lpcrel_hi1>:
80006ff8:	002045b7          	lui	a1,0x204
80006ffc:	24858593          	addi	a1,a1,584 # 204248 <__heap_end__>
80007000:	8d89                	sub	a1,a1,a0
80007002:	a009                	j	80007004 <__SEGGER_RTL_init_heap>

Disassembly of section .text.libc.__SEGGER_RTL_init_heap:

80007004 <__SEGGER_RTL_init_heap>:
80007004:	4621                	li	a2,8
80007006:	00c5e963          	bltu	a1,a2,80007018 <__SEGGER_RTL_init_heap+0x14>
8000700a:	01200637          	lui	a2,0x1200
8000700e:	06a62a23          	sw	a0,116(a2) # 1200074 <__SEGGER_RTL_heap_globals.0>
80007012:	00052023          	sw	zero,0(a0)
80007016:	c14c                	sw	a1,4(a0)
80007018:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_toupper:

8000701a <__SEGGER_RTL_ascii_toupper>:
8000701a:	f9f50593          	addi	a1,a0,-97
8000701e:	01a5b593          	sltiu	a1,a1,26
80007022:	40b005b3          	neg	a1,a1
80007026:	9981                	andi	a1,a1,-32
80007028:	952e                	add	a0,a0,a1
8000702a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_tolower:

8000702c <__SEGGER_RTL_ascii_tolower>:
8000702c:	fbf50593          	addi	a1,a0,-65
80007030:	01a5b593          	sltiu	a1,a1,26
80007034:	0596                	slli	a1,a1,0x5
80007036:	8d4d                	or	a0,a0,a1
80007038:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towupper:

8000703a <__SEGGER_RTL_ascii_towupper>:
8000703a:	f9f50593          	addi	a1,a0,-97
8000703e:	01a5b593          	sltiu	a1,a1,26
80007042:	40b005b3          	neg	a1,a1
80007046:	9981                	andi	a1,a1,-32
80007048:	952e                	add	a0,a0,a1
8000704a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towlower:

8000704c <__SEGGER_RTL_ascii_towlower>:
8000704c:	fbf50593          	addi	a1,a0,-65
80007050:	01a5b593          	sltiu	a1,a1,26
80007054:	0596                	slli	a1,a1,0x5
80007056:	8d4d                	or	a0,a0,a1
80007058:	8082                	ret

Disassembly of section .text.pwmv2_get_default_config:

8000705a <pwmv2_get_default_config>:
{
8000705a:	7179                	addi	sp,sp,-48
8000705c:	c62a                	sw	a0,12(sp)
    *config = (pwmv2_config_t){0};
8000705e:	47b2                	lw	a5,12(sp)
80007060:	0007a023          	sw	zero,0(a5)
80007064:	0007a223          	sw	zero,4(a5)
80007068:	0007a423          	sw	zero,8(a5)
8000706c:	0007a623          	sw	zero,12(a5)
80007070:	0007a823          	sw	zero,16(a5)
80007074:	0007aa23          	sw	zero,20(a5)
80007078:	0007ac23          	sw	zero,24(a5)
}
8000707c:	0001                	nop
8000707e:	6145                	addi	sp,sp,48
80007080:	8082                	ret

Disassembly of section .text.pwmv2_issue_shadow_register_lock_event:

80007082 <pwmv2_issue_shadow_register_lock_event>:
{
80007082:	1141                	addi	sp,sp,-16
80007084:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
80007086:	47b2                	lw	a5,12(sp)
80007088:	5ff8                	lw	a4,124(a5)
8000708a:	800007b7          	lui	a5,0x80000
8000708e:	8f5d                	or	a4,a4,a5
80007090:	47b2                	lw	a5,12(sp)
80007092:	dff8                	sw	a4,124(a5)
}
80007094:	0001                	nop
80007096:	0141                	addi	sp,sp,16
80007098:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

8000709a <pwmv2_shadow_register_lock>:
{
8000709a:	1141                	addi	sp,sp,-16
8000709c:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
8000709e:	47b2                	lw	a5,12(sp)
800070a0:	5ff8                	lw	a4,124(a5)
800070a2:	800007b7          	lui	a5,0x80000
800070a6:	8f5d                	or	a4,a4,a5
800070a8:	47b2                	lw	a5,12(sp)
800070aa:	dff8                	sw	a4,124(a5)
}
800070ac:	0001                	nop
800070ae:	0141                	addi	sp,sp,16
800070b0:	8082                	ret

Disassembly of section .text.pwmv2_enable_multi_counter_sync:

800070b2 <pwmv2_enable_multi_counter_sync>:
{
800070b2:	1141                	addi	sp,sp,-16
800070b4:	c62a                	sw	a0,12(sp)
800070b6:	87ae                	mv	a5,a1
800070b8:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~(PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask));
800070bc:	47b2                	lw	a5,12(sp)
800070be:	5407a703          	lw	a4,1344(a5) # 80000540 <__NOR_CFG_OPTION_segment_used_end__+0x130>
800070c2:	00b14783          	lbu	a5,11(sp)
800070c6:	8bbd                	andi	a5,a5,15
800070c8:	fff7c793          	not	a5,a5
800070cc:	8f7d                	and	a4,a4,a5
800070ce:	47b2                	lw	a5,12(sp)
800070d0:	54e7a023          	sw	a4,1344(a5)
    fencerw();
800070d4:	0330000f          	fence	rw,rw
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask);
800070d8:	47b2                	lw	a5,12(sp)
800070da:	5407a703          	lw	a4,1344(a5)
800070de:	00b14783          	lbu	a5,11(sp)
800070e2:	8bbd                	andi	a5,a5,15
800070e4:	8f5d                	or	a4,a4,a5
800070e6:	47b2                	lw	a5,12(sp)
800070e8:	54e7a023          	sw	a4,1344(a5)
}
800070ec:	0001                	nop
800070ee:	0141                	addi	sp,sp,16
800070f0:	8082                	ret

Disassembly of section .text.pwmv2_start_pwm_output_sync:

800070f2 <pwmv2_start_pwm_output_sync>:
{
800070f2:	1141                	addi	sp,sp,-16
800070f4:	c62a                	sw	a0,12(sp)
800070f6:	87ae                	mv	a5,a1
800070f8:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_CNT_SW_START_SET(mask);
800070fc:	47b2                	lw	a5,12(sp)
800070fe:	5407a703          	lw	a4,1344(a5)
80007102:	00b14783          	lbu	a5,11(sp)
80007106:	01079693          	slli	a3,a5,0x10
8000710a:	000f07b7          	lui	a5,0xf0
8000710e:	8ff5                	and	a5,a5,a3
80007110:	8f5d                	or	a4,a4,a5
80007112:	47b2                	lw	a5,12(sp)
80007114:	54e7a023          	sw	a4,1344(a5) # f0540 <__AXI_SRAM_segment_size__+0x70540>
}
80007118:	0001                	nop
8000711a:	0141                	addi	sp,sp,16
8000711c:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

8000711e <pwmv2_set_shadow_val>:
{
8000711e:	1141                	addi	sp,sp,-16
80007120:	c62a                	sw	a0,12(sp)
80007122:	87ae                	mv	a5,a1
80007124:	c232                	sw	a2,4(sp)
80007126:	00f105a3          	sb	a5,11(sp)
8000712a:	87b6                	mv	a5,a3
8000712c:	00f10523          	sb	a5,10(sp)
80007130:	87ba                	mv	a5,a4
80007132:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
80007136:	4792                	lw	a5,4(sp)
80007138:	00879713          	slli	a4,a5,0x8
8000713c:	00914783          	lbu	a5,9(sp)
80007140:	079e                	slli	a5,a5,0x7
80007142:	00f766b3          	or	a3,a4,a5
80007146:	00a14703          	lbu	a4,10(sp)
8000714a:	00b14783          	lbu	a5,11(sp)
8000714e:	8f55                	or	a4,a4,a3
80007150:	46b2                	lw	a3,12(sp)
80007152:	078a                	slli	a5,a5,0x2
80007154:	97b6                	add	a5,a5,a3
80007156:	c798                	sw	a4,8(a5)
}
80007158:	0001                	nop
8000715a:	0141                	addi	sp,sp,16
8000715c:	8082                	ret

Disassembly of section .text.pwmv2_set_reload_update_time:

8000715e <pwmv2_set_reload_update_time>:
{
8000715e:	1141                	addi	sp,sp,-16
80007160:	c62a                	sw	a0,12(sp)
80007162:	87ae                	mv	a5,a1
80007164:	8732                	mv	a4,a2
80007166:	00f105a3          	sb	a5,11(sp)
8000716a:	87ba                	mv	a5,a4
8000716c:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG0 = (pwm_x->CNT[counter].CFG0 & ~(PWMV2_CNT_CFG0_RLD_UPDATE_TIME_MASK)) | PWMV2_CNT_CFG0_RLD_UPDATE_TIME_SET(update);
80007170:	00b14783          	lbu	a5,11(sp)
80007174:	4732                	lw	a4,12(sp)
80007176:	05078793          	addi	a5,a5,80
8000717a:	0792                	slli	a5,a5,0x4
8000717c:	97ba                	add	a5,a5,a4
8000717e:	439c                	lw	a5,0(a5)
80007180:	cff7f693          	andi	a3,a5,-769
80007184:	00a14783          	lbu	a5,10(sp)
80007188:	07a2                	slli	a5,a5,0x8
8000718a:	3007f713          	andi	a4,a5,768
8000718e:	00b14783          	lbu	a5,11(sp)
80007192:	8f55                	or	a4,a4,a3
80007194:	46b2                	lw	a3,12(sp)
80007196:	05078793          	addi	a5,a5,80
8000719a:	0792                	slli	a5,a5,0x4
8000719c:	97b6                	add	a5,a5,a3
8000719e:	c398                	sw	a4,0(a5)
}
800071a0:	0001                	nop
800071a2:	0141                	addi	sp,sp,16
800071a4:	8082                	ret

Disassembly of section .text.pwmv2_reset_counter:

800071a6 <pwmv2_reset_counter>:
{
800071a6:	1141                	addi	sp,sp,-16
800071a8:	c62a                	sw	a0,12(sp)
800071aa:	87ae                	mv	a5,a1
800071ac:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_SET((1 << counter));
800071b0:	47b2                	lw	a5,12(sp)
800071b2:	5407a703          	lw	a4,1344(a5)
800071b6:	00b14783          	lbu	a5,11(sp)
800071ba:	4685                	li	a3,1
800071bc:	00f697b3          	sll	a5,a3,a5
800071c0:	00879693          	slli	a3,a5,0x8
800071c4:	6785                	lui	a5,0x1
800071c6:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
800071ca:	8ff5                	and	a5,a5,a3
800071cc:	8f5d                	or	a4,a4,a5
800071ce:	47b2                	lw	a5,12(sp)
800071d0:	54e7a023          	sw	a4,1344(a5)
}
800071d4:	0001                	nop
800071d6:	0141                	addi	sp,sp,16
800071d8:	8082                	ret

Disassembly of section .text.adc16_get_status_flags:

800071da <adc16_get_status_flags>:
 * @param[in] ptr An ADC16 peripheral base address.
 * @return A mask indicating all corresponding interrupt statuses.
 * @retval A mask. Please refer to @ref adc16_irq_event_t.
 */
static inline uint32_t adc16_get_status_flags(ADC16_Type *ptr)
{
800071da:	1141                	addi	sp,sp,-16
800071dc:	c62a                	sw	a0,12(sp)
    return ptr->INT_STS;
800071de:	4732                	lw	a4,12(sp)
800071e0:	6785                	lui	a5,0x1
800071e2:	97ba                	add	a5,a5,a4
800071e4:	1107a783          	lw	a5,272(a5) # 1110 <__NOR_CFG_OPTION_segment_size__+0x510>
}
800071e8:	853e                	mv	a0,a5
800071ea:	0141                	addi	sp,sp,16
800071ec:	8082                	ret

Disassembly of section .text.adc16_clear_status_flags:

800071ee <adc16_clear_status_flags>:
 * @param[in] mask A mask that means the specified flags to be cleared. Please refer to @ref adc16_irq_event_t.
 *
 * @note Only the specified flags can be cleared by writing the INT_STS register.
 */
static inline void adc16_clear_status_flags(ADC16_Type *ptr, uint32_t mask)
{
800071ee:	1141                	addi	sp,sp,-16
800071f0:	c62a                	sw	a0,12(sp)
800071f2:	c42e                	sw	a1,8(sp)
    ptr->INT_STS = mask;
800071f4:	4732                	lw	a4,12(sp)
800071f6:	6785                	lui	a5,0x1
800071f8:	97ba                	add	a5,a5,a4
800071fa:	4722                	lw	a4,8(sp)
800071fc:	10e7a823          	sw	a4,272(a5) # 1110 <__NOR_CFG_OPTION_segment_size__+0x510>
}
80007200:	0001                	nop
80007202:	0141                	addi	sp,sp,16
80007204:	8082                	ret

Disassembly of section .text.adc16_enable_interrupts:

80007206 <adc16_enable_interrupts>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] mask A mask indicating the specified ADC interrupt events. Please refer to @ref adc16_irq_event_t.
 */
static inline void adc16_enable_interrupts(ADC16_Type *ptr, uint32_t mask)
{
80007206:	1141                	addi	sp,sp,-16
80007208:	c62a                	sw	a0,12(sp)
8000720a:	c42e                	sw	a1,8(sp)
    ptr->INT_EN |= mask;
8000720c:	4732                	lw	a4,12(sp)
8000720e:	6785                	lui	a5,0x1
80007210:	97ba                	add	a5,a5,a4
80007212:	1147a703          	lw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
80007216:	47a2                	lw	a5,8(sp)
80007218:	8f5d                	or	a4,a4,a5
8000721a:	46b2                	lw	a3,12(sp)
8000721c:	6785                	lui	a5,0x1
8000721e:	97b6                	add	a5,a5,a3
80007220:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
}
80007224:	0001                	nop
80007226:	0141                	addi	sp,sp,16
80007228:	8082                	ret

Disassembly of section .text.hpm_adc_init_default_config:

8000722a <hpm_adc_init_default_config>:
{
8000722a:	1101                	addi	sp,sp,-32
8000722c:	ce06                	sw	ra,28(sp)
8000722e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007230:	47b2                	lw	a5,12(sp)
80007232:	0007c703          	lbu	a4,0(a5)
80007236:	4785                	li	a5,1
80007238:	00f70d63          	beq	a4,a5,80007252 <.L29>
    } else if (config->module == adc_module_adc16) {
8000723c:	47b2                	lw	a5,12(sp)
8000723e:	0007c703          	lbu	a4,0(a5)
80007242:	4789                	li	a5,2
80007244:	00f71763          	bne	a4,a5,80007252 <.L29>
        adc16_get_default_config(&config->config.adc16);
80007248:	47b2                	lw	a5,12(sp)
8000724a:	07a1                	addi	a5,a5,8
8000724c:	853e                	mv	a0,a5
8000724e:	ce2fe0ef          	jal	80005730 <adc16_get_default_config>

80007252 <.L29>:
}
80007252:	0001                	nop
80007254:	40f2                	lw	ra,28(sp)
80007256:	6105                	addi	sp,sp,32
80007258:	8082                	ret

Disassembly of section .text.hpm_adc_init_channel_default_config:

8000725a <hpm_adc_init_channel_default_config>:
{
8000725a:	1101                	addi	sp,sp,-32
8000725c:	ce06                	sw	ra,28(sp)
8000725e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007260:	47b2                	lw	a5,12(sp)
80007262:	0007c703          	lbu	a4,0(a5)
80007266:	4785                	li	a5,1
80007268:	00f70d63          	beq	a4,a5,80007282 <.L32>
    } else if (config->module == adc_module_adc16) {
8000726c:	47b2                	lw	a5,12(sp)
8000726e:	0007c703          	lbu	a4,0(a5)
80007272:	4789                	li	a5,2
80007274:	00f71763          	bne	a4,a5,80007282 <.L32>
        adc16_get_channel_default_config(&config->config.adc16_ch);
80007278:	47b2                	lw	a5,12(sp)
8000727a:	07a1                	addi	a5,a5,8
8000727c:	853e                	mv	a0,a5
8000727e:	3b3010ef          	jal	80008e30 <adc16_get_channel_default_config>

80007282 <.L32>:
}
80007282:	0001                	nop
80007284:	40f2                	lw	ra,28(sp)
80007286:	6105                	addi	sp,sp,32
80007288:	8082                	ret

Disassembly of section .text.hpm_adc_init:

8000728a <hpm_adc_init>:
{
8000728a:	1101                	addi	sp,sp,-32
8000728c:	ce06                	sw	ra,28(sp)
8000728e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007290:	47b2                	lw	a5,12(sp)
80007292:	0007c703          	lbu	a4,0(a5)
80007296:	4785                	li	a5,1
80007298:	00f71463          	bne	a4,a5,800072a0 <.L34>
        return status_invalid_argument;
8000729c:	4789                	li	a5,2
8000729e:	a015                	j	800072c2 <.L35>

800072a0 <.L34>:
    } else if (config->module == adc_module_adc16) {
800072a0:	47b2                	lw	a5,12(sp)
800072a2:	0007c703          	lbu	a4,0(a5)
800072a6:	4789                	li	a5,2
800072a8:	00f71c63          	bne	a4,a5,800072c0 <.L36>
        return adc16_init(config->adc_base.adc16, &config->config.adc16);
800072ac:	47b2                	lw	a5,12(sp)
800072ae:	43d8                	lw	a4,4(a5)
800072b0:	47b2                	lw	a5,12(sp)
800072b2:	07a1                	addi	a5,a5,8
800072b4:	85be                	mv	a1,a5
800072b6:	853a                	mv	a0,a4
800072b8:	6f1010ef          	jal	800091a8 <adc16_init>
800072bc:	87aa                	mv	a5,a0
800072be:	a011                	j	800072c2 <.L35>

800072c0 <.L36>:
        return status_invalid_argument;
800072c0:	4789                	li	a5,2

800072c2 <.L35>:
}
800072c2:	853e                	mv	a0,a5
800072c4:	40f2                	lw	ra,28(sp)
800072c6:	6105                	addi	sp,sp,32
800072c8:	8082                	ret

Disassembly of section .text.hpm_adc_channel_init:

800072ca <hpm_adc_channel_init>:
{
800072ca:	1101                	addi	sp,sp,-32
800072cc:	ce06                	sw	ra,28(sp)
800072ce:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
800072d0:	47b2                	lw	a5,12(sp)
800072d2:	0007c703          	lbu	a4,0(a5)
800072d6:	4785                	li	a5,1
800072d8:	00f71463          	bne	a4,a5,800072e0 <.L38>
        return status_invalid_argument;
800072dc:	4789                	li	a5,2
800072de:	a015                	j	80007302 <.L39>

800072e0 <.L38>:
    } else if (config->module == adc_module_adc16) {
800072e0:	47b2                	lw	a5,12(sp)
800072e2:	0007c703          	lbu	a4,0(a5)
800072e6:	4789                	li	a5,2
800072e8:	00f71c63          	bne	a4,a5,80007300 <.L40>
        return adc16_init_channel(config->adc_base.adc16, &config->config.adc16_ch);
800072ec:	47b2                	lw	a5,12(sp)
800072ee:	43d8                	lw	a4,4(a5)
800072f0:	47b2                	lw	a5,12(sp)
800072f2:	07a1                	addi	a5,a5,8
800072f4:	85be                	mv	a1,a5
800072f6:	853a                	mv	a0,a4
800072f8:	7f7010ef          	jal	800092ee <adc16_init_channel>
800072fc:	87aa                	mv	a5,a0
800072fe:	a011                	j	80007302 <.L39>

80007300 <.L40>:
        return status_invalid_argument;
80007300:	4789                	li	a5,2

80007302 <.L39>:
}
80007302:	853e                	mv	a0,a5
80007304:	40f2                	lw	ra,28(sp)
80007306:	6105                	addi	sp,sp,32
80007308:	8082                	ret

Disassembly of section .text.hpm_adc_set_preempt_config:

8000730a <hpm_adc_set_preempt_config>:
{
8000730a:	1101                	addi	sp,sp,-32
8000730c:	ce06                	sw	ra,28(sp)
8000730e:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007310:	47b2                	lw	a5,12(sp)
80007312:	0007c703          	lbu	a4,0(a5)
80007316:	4785                	li	a5,1
80007318:	00f71463          	bne	a4,a5,80007320 <.L42>
        return status_invalid_argument;
8000731c:	4789                	li	a5,2
8000731e:	a015                	j	80007342 <.L43>

80007320 <.L42>:
    } else if (config->module == adc_module_adc16) {
80007320:	47b2                	lw	a5,12(sp)
80007322:	0007c703          	lbu	a4,0(a5)
80007326:	4789                	li	a5,2
80007328:	00f71c63          	bne	a4,a5,80007340 <.L44>
        return adc16_set_pmt_config(config->adc_base.adc16, &config->config.adc16);
8000732c:	47b2                	lw	a5,12(sp)
8000732e:	43d8                	lw	a4,4(a5)
80007330:	47b2                	lw	a5,12(sp)
80007332:	07a1                	addi	a5,a5,8
80007334:	85be                	mv	a1,a5
80007336:	853a                	mv	a0,a4
80007338:	062020ef          	jal	8000939a <adc16_set_pmt_config>
8000733c:	87aa                	mv	a5,a0
8000733e:	a011                	j	80007342 <.L43>

80007340 <.L44>:
        return status_invalid_argument;
80007340:	4789                	li	a5,2

80007342 <.L43>:
}
80007342:	853e                	mv	a0,a5
80007344:	40f2                	lw	ra,28(sp)
80007346:	6105                	addi	sp,sp,32
80007348:	8082                	ret

Disassembly of section .text.hpm_adc_init_pmt_dma:

8000734a <hpm_adc_init_pmt_dma>:
{
8000734a:	1101                	addi	sp,sp,-32
8000734c:	ce06                	sw	ra,28(sp)
8000734e:	c62a                	sw	a0,12(sp)
80007350:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
80007352:	47b2                	lw	a5,12(sp)
80007354:	0007c703          	lbu	a4,0(a5)
80007358:	4785                	li	a5,1
8000735a:	00f70e63          	beq	a4,a5,80007376 <.L47>
    } else if (ptr->module == adc_module_adc16) {
8000735e:	47b2                	lw	a5,12(sp)
80007360:	0007c703          	lbu	a4,0(a5)
80007364:	4789                	li	a5,2
80007366:	00f71863          	bne	a4,a5,80007376 <.L47>
        adc16_init_pmt_dma(ptr->adc_base.adc16, addr);
8000736a:	47b2                	lw	a5,12(sp)
8000736c:	43dc                	lw	a5,4(a5)
8000736e:	45a2                	lw	a1,8(sp)
80007370:	853e                	mv	a0,a5
80007372:	9cdfc0ef          	jal	80003d3e <adc16_init_pmt_dma>

80007376 <.L47>:
}
80007376:	0001                	nop
80007378:	40f2                	lw	ra,28(sp)
8000737a:	6105                	addi	sp,sp,32
8000737c:	8082                	ret

Disassembly of section .text.hpm_adc_clear_status_flags:

8000737e <hpm_adc_clear_status_flags>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] mask Mask value for flags to be cleared. Refer to "adc12_irq_event_t". Refer to "adc16_irq_event_t".
 */
static inline void hpm_adc_clear_status_flags(adc_type *ptr, uint32_t mask)
{
8000737e:	1101                	addi	sp,sp,-32
80007380:	ce06                	sw	ra,28(sp)
80007382:	c62a                	sw	a0,12(sp)
80007384:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
80007386:	47b2                	lw	a5,12(sp)
80007388:	0007c703          	lbu	a4,0(a5)
8000738c:	4785                	li	a5,1
8000738e:	00f70d63          	beq	a4,a5,800073a8 <.L54>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_clear_status_flags(ptr->adc_base.adc12, mask);
#endif
    } else if (ptr->module == adc_module_adc16) {
80007392:	47b2                	lw	a5,12(sp)
80007394:	0007c703          	lbu	a4,0(a5)
80007398:	4789                	li	a5,2
8000739a:	00f71763          	bne	a4,a5,800073a8 <.L54>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_clear_status_flags(ptr->adc_base.adc16, mask);
8000739e:	47b2                	lw	a5,12(sp)
800073a0:	43dc                	lw	a5,4(a5)
800073a2:	45a2                	lw	a1,8(sp)
800073a4:	853e                	mv	a0,a5
800073a6:	35a1                	jal	800071ee <adc16_clear_status_flags>

800073a8 <.L54>:
#endif
    }
}
800073a8:	0001                	nop
800073aa:	40f2                	lw	ra,28(sp)
800073ac:	6105                	addi	sp,sp,32
800073ae:	8082                	ret

Disassembly of section .text.hpm_adc_enable_interrupts:

800073b0 <hpm_adc_enable_interrupts>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] mask Mask value for interrupt events. Refer to "adc12_irq_event_t".Refer to "adc16_irq_event_t".
 */
static inline void hpm_adc_enable_interrupts(adc_type *ptr, uint32_t mask)
{
800073b0:	1101                	addi	sp,sp,-32
800073b2:	ce06                	sw	ra,28(sp)
800073b4:	c62a                	sw	a0,12(sp)
800073b6:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
800073b8:	47b2                	lw	a5,12(sp)
800073ba:	0007c703          	lbu	a4,0(a5)
800073be:	4785                	li	a5,1
800073c0:	00f70d63          	beq	a4,a5,800073da <.L57>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_enable_interrupts(ptr->adc_base.adc12, mask);
#endif
    } else if (ptr->module == adc_module_adc16) {
800073c4:	47b2                	lw	a5,12(sp)
800073c6:	0007c703          	lbu	a4,0(a5)
800073ca:	4789                	li	a5,2
800073cc:	00f71763          	bne	a4,a5,800073da <.L57>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_enable_interrupts(ptr->adc_base.adc16, mask);
800073d0:	47b2                	lw	a5,12(sp)
800073d2:	43dc                	lw	a5,4(a5)
800073d4:	45a2                	lw	a1,8(sp)
800073d6:	853e                	mv	a0,a5
800073d8:	353d                	jal	80007206 <adc16_enable_interrupts>

800073da <.L57>:
#endif
    }
}
800073da:	0001                	nop
800073dc:	40f2                	lw	ra,28(sp)
800073de:	6105                	addi	sp,sp,32
800073e0:	8082                	ret

Disassembly of section .text.qei_init:

800073e2 <qei_init>:
{
800073e2:	1101                	addi	sp,sp,-32
800073e4:	ce06                	sw	ra,28(sp)
    qeiv2_mode_config_t mode_config = {0};
800073e6:	c002                	sw	zero,0(sp)
800073e8:	c202                	sw	zero,4(sp)
800073ea:	c402                	sw	zero,8(sp)
800073ec:	c602                	sw	zero,12(sp)
    init_qei_trgm_pins();
800073ee:	6f7000ef          	jal	800082e4 <init_qei_trgm_pins>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_a, false, qeiv2_filter_mode_delay, true, 100);
800073f2:	06400793          	li	a5,100
800073f6:	4705                	li	a4,1
800073f8:	4695                	li	a3,5
800073fa:	4601                	li	a2,0
800073fc:	4581                	li	a1,0
800073fe:	f0400537          	lui	a0,0xf0400
80007402:	db0fe0ef          	jal	800059b2 <qeiv2_config_filter>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_b, false, qeiv2_filter_mode_delay, true, 100);
80007406:	06400793          	li	a5,100
8000740a:	4705                	li	a4,1
8000740c:	4695                	li	a3,5
8000740e:	4601                	li	a2,0
80007410:	4585                	li	a1,1
80007412:	f0400537          	lui	a0,0xf0400
80007416:	d9cfe0ef          	jal	800059b2 <qeiv2_config_filter>
    mode_config.work_mode = qeiv2_work_mode_abz;
8000741a:	00010023          	sb	zero,0(sp)
    mode_config.spd_tmr_content_sel = qeiv2_spd_tmr_as_spd_tm;
8000741e:	000100a3          	sb	zero,1(sp)
    mode_config.z_count_inc_mode = qeiv2_z_count_inc_on_phase_count_max;
80007422:	4785                	li	a5,1
80007424:	00f10123          	sb	a5,2(sp)
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
80007428:	6785                	lui	a5,0x1
8000742a:	fa078793          	addi	a5,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
8000742e:	c23e                	sw	a5,4(sp)
    mode_config.z_cali_enable = false;
80007430:	00010423          	sb	zero,8(sp)
    mode_config.z_cali_ignore_ab = false;
80007434:	000104a3          	sb	zero,9(sp)
    mode_config.phcnt_idx = 0;
80007438:	c602                	sw	zero,12(sp)
    qeiv2_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
8000743a:	878a                	mv	a5,sp
8000743c:	85be                	mv	a1,a5
8000743e:	f0400537          	lui	a0,0xf0400
80007442:	c9afe0ef          	jal	800058dc <qeiv2_config_mode>
}
80007446:	0001                	nop
80007448:	40f2                	lw	ra,28(sp)
8000744a:	6105                	addi	sp,sp,32
8000744c:	8082                	ret

Disassembly of section .text.get_motor_angle:

8000744e <get_motor_angle>:
{
8000744e:	1101                	addi	sp,sp,-32
80007450:	ce06                	sw	ra,28(sp)
    float theta = 0;
80007452:	c602                	sw	zero,12(sp)
    hpm_mcl_abz_get_theta(BLDC_MOTOR_QEI_BASE, BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV,
80007454:	0078                	addi	a4,sp,12
80007456:	9081a787          	flw	fa5,-1784(gp) # 800031a0 <.LC0>
8000745a:	863a                	mv	a2,a4
8000745c:	20f78553          	fmv.s	fa0,fa5
80007460:	6785                	lui	a5,0x1
80007462:	fa078593          	addi	a1,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
80007466:	f0400537          	lui	a0,0xf0400
8000746a:	e06fe0ef          	jal	80005a70 <hpm_mcl_abz_get_theta>
    return theta;
8000746e:	67b2                	flw	fa5,12(sp)
}
80007470:	20f78553          	fmv.s	fa0,fa5
80007474:	40f2                	lw	ra,28(sp)
80007476:	6105                	addi	sp,sp,32
80007478:	8082                	ret

Disassembly of section .text.get_current_u:

8000747a <get_current_u>:
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCU_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_u_midpoint;
8000747a:	002007b7          	lui	a5,0x200
8000747e:	00078793          	mv	a5,a5
80007482:	439c                	lw	a5,0(a5)
80007484:	0047d713          	srli	a4,a5,0x4
80007488:	6785                	lui	a5,0x1
8000748a:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
8000748c:	8f7d                	and	a4,a4,a5
8000748e:	002007b7          	lui	a5,0x200
80007492:	2407a783          	lw	a5,576(a5) # 200240 <adc_u_midpoint>
80007496:	40f707b3          	sub	a5,a4,a5
}
8000749a:	853e                	mv	a0,a5
8000749c:	8082                	ret

Disassembly of section .text.calculate_mt_speed:

8000749e <calculate_mt_speed>:
{
8000749e:	1101                	addi	sp,sp,-32
800074a0:	c62a                	sw	a0,12(sp)
800074a2:	e42a                	fsw	fa0,8(sp)
800074a4:	e22e                	fsw	fa1,4(sp)
    float theta_delta = current_theta - mt->theta_last;
800074a6:	47b2                	lw	a5,12(sp)
800074a8:	639c                	flw	fa5,0(a5)
800074aa:	6722                	flw	fa4,8(sp)
800074ac:	08f777d3          	fsub.s	fa5,fa4,fa5
800074b0:	ec3e                	fsw	fa5,24(sp)
    if (theta_delta > MCL_PI) {
800074b2:	6762                	flw	fa4,24(sp)
800074b4:	9201a787          	flw	fa5,-1760(gp) # 800031b8 <.LC8>
800074b8:	a0e797d3          	flt.s	a5,fa5,fa4
800074bc:	e391                	bnez	a5,800074c0 <.L94>
800074be:	a801                	j	800074ce <.L97>

800074c0 <.L94>:
        theta_delta -= (2.0f * MCL_PI);
800074c0:	6762                	flw	fa4,24(sp)
800074c2:	9241a787          	flw	fa5,-1756(gp) # 800031bc <.LC9>
800074c6:	08f777d3          	fsub.s	fa5,fa4,fa5
800074ca:	ec3e                	fsw	fa5,24(sp)
800074cc:	a831                	j	800074e8 <.L88>

800074ce <.L97>:
    } else if (theta_delta < -MCL_PI) {
800074ce:	6762                	flw	fa4,24(sp)
800074d0:	9281a787          	flw	fa5,-1752(gp) # 800031c0 <.LC10>
800074d4:	a0f717d3          	flt.s	a5,fa4,fa5
800074d8:	e391                	bnez	a5,800074dc <.L95>
800074da:	a039                	j	800074e8 <.L88>

800074dc <.L95>:
        theta_delta += (2.0f * MCL_PI);
800074dc:	6762                	flw	fa4,24(sp)
800074de:	9241a787          	flw	fa5,-1756(gp) # 800031bc <.LC9>
800074e2:	00f777d3          	fadd.s	fa5,fa4,fa5
800074e6:	ec3e                	fsw	fa5,24(sp)

800074e8 <.L88>:
    mt->ts_sigma += dt;
800074e8:	47b2                	lw	a5,12(sp)
800074ea:	67d8                	flw	fa4,12(a5)
800074ec:	6792                	flw	fa5,4(sp)
800074ee:	00f777d3          	fadd.s	fa5,fa4,fa5
800074f2:	47b2                	lw	a5,12(sp)
800074f4:	e7dc                	fsw	fa5,12(a5)
    mt->theta_sigma += theta_delta;
800074f6:	47b2                	lw	a5,12(sp)
800074f8:	6798                	flw	fa4,8(a5)
800074fa:	67e2                	flw	fa5,24(sp)
800074fc:	00f777d3          	fadd.s	fa5,fa4,fa5
80007500:	47b2                	lw	a5,12(sp)
80007502:	e79c                	fsw	fa5,8(a5)
    if (current_theta != mt->theta_last) {
80007504:	47b2                	lw	a5,12(sp)
80007506:	639c                	flw	fa5,0(a5)
80007508:	6722                	flw	fa4,8(sp)
8000750a:	a0f727d3          	feq.s	a5,fa4,fa5
8000750e:	ef99                	bnez	a5,8000752c <.L90>
        current_speed = mt->theta_sigma / mt->ts_sigma;
80007510:	47b2                	lw	a5,12(sp)
80007512:	6798                	flw	fa4,8(a5)
80007514:	47b2                	lw	a5,12(sp)
80007516:	67dc                	flw	fa5,12(a5)
80007518:	18f777d3          	fdiv.s	fa5,fa4,fa5
8000751c:	ee3e                	fsw	fa5,28(sp)
        mt->ts_sigma = 0.0f;
8000751e:	47b2                	lw	a5,12(sp)
80007520:	0007a623          	sw	zero,12(a5)
        mt->theta_sigma = 0.0f;
80007524:	47b2                	lw	a5,12(sp)
80007526:	0007a423          	sw	zero,8(a5)
8000752a:	a01d                	j	80007550 <.L91>

8000752c <.L90>:
        current_speed = mt->speed_last;
8000752c:	47b2                	lw	a5,12(sp)
8000752e:	63dc                	flw	fa5,4(a5)
80007530:	ee3e                	fsw	fa5,28(sp)
        if (mt->ts_sigma > 0.05f) { 
80007532:	47b2                	lw	a5,12(sp)
80007534:	67d8                	flw	fa4,12(a5)
80007536:	92c1a787          	flw	fa5,-1748(gp) # 800031c4 <.LC11>
8000753a:	a0e797d3          	flt.s	a5,fa5,fa4
8000753e:	e391                	bnez	a5,80007542 <.L96>
80007540:	a801                	j	80007550 <.L91>

80007542 <.L96>:
            current_speed = 0.0f;
80007542:	ce02                	sw	zero,28(sp)
            mt->ts_sigma = 0.0f;
80007544:	47b2                	lw	a5,12(sp)
80007546:	0007a623          	sw	zero,12(a5)
            mt->theta_sigma = 0.0f;
8000754a:	47b2                	lw	a5,12(sp)
8000754c:	0007a423          	sw	zero,8(a5)

80007550 <.L91>:
    mt->speed_last = current_speed;
80007550:	47b2                	lw	a5,12(sp)
80007552:	67f2                	flw	fa5,28(sp)
80007554:	e3dc                	fsw	fa5,4(a5)
    mt->theta_last = current_theta;
80007556:	47b2                	lw	a5,12(sp)
80007558:	67a2                	flw	fa5,8(sp)
8000755a:	e39c                	fsw	fa5,0(a5)
    return current_speed;
8000755c:	67f2                	flw	fa5,28(sp)
}
8000755e:	20f78553          	fmv.s	fa0,fa5
80007562:	6105                	addi	sp,sp,32
80007564:	8082                	ret

Disassembly of section .text.PID_Compute:

80007566 <PID_Compute>:
{
80007566:	7179                	addi	sp,sp,-48
80007568:	c62a                	sw	a0,12(sp)
8000756a:	e42a                	fsw	fa0,8(sp)
8000756c:	e22e                	fsw	fa1,4(sp)
    float error = target - current;
8000756e:	6722                	flw	fa4,8(sp)
80007570:	6792                	flw	fa5,4(sp)
80007572:	08f777d3          	fsub.s	fa5,fa4,fa5
80007576:	f43e                	fsw	fa5,40(sp)
    float p_out = pid->kp * error;
80007578:	47b2                	lw	a5,12(sp)
8000757a:	639c                	flw	fa5,0(a5)
8000757c:	7722                	flw	fa4,40(sp)
8000757e:	10f777d3          	fmul.s	fa5,fa4,fa5
80007582:	f23e                	fsw	fa5,36(sp)
    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
80007584:	47b2                	lw	a5,12(sp)
80007586:	6fd8                	flw	fa4,28(a5)
80007588:	47b2                	lw	a5,12(sp)
8000758a:	6bdc                	flw	fa5,20(a5)
8000758c:	a0e787d3          	fle.s	a5,fa5,fa4
80007590:	e391                	bnez	a5,80007594 <.L116>
80007592:	a039                	j	800075a0 <.L99>

80007594 <.L116>:
80007594:	77a2                	flw	fa5,40(sp)
80007596:	f0000753          	fmv.w.x	fa4,zero
8000759a:	a0f717d3          	flt.s	a5,fa4,fa5
8000759e:	e395                	bnez	a5,800075c2 <.L101>

800075a0 <.L99>:
                      (pid->last_output <= -pid->output_limit && error < 0);
800075a0:	47b2                	lw	a5,12(sp)
800075a2:	6fd8                	flw	fa4,28(a5)
800075a4:	47b2                	lw	a5,12(sp)
800075a6:	6bdc                	flw	fa5,20(a5)
800075a8:	20f797d3          	fneg.s	fa5,fa5
    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
800075ac:	a0f707d3          	fle.s	a5,fa4,fa5
800075b0:	e391                	bnez	a5,800075b4 <.L117>
800075b2:	a811                	j	800075c6 <.L102>

800075b4 <.L117>:
                      (pid->last_output <= -pid->output_limit && error < 0);
800075b4:	77a2                	flw	fa5,40(sp)
800075b6:	f0000753          	fmv.w.x	fa4,zero
800075ba:	a0e797d3          	flt.s	a5,fa5,fa4
800075be:	e391                	bnez	a5,800075c2 <.L101>
800075c0:	a019                	j	800075c6 <.L102>

800075c2 <.L101>:
    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
800075c2:	4785                	li	a5,1
800075c4:	a011                	j	800075c8 <.L105>

800075c6 <.L102>:
800075c6:	4781                	li	a5,0

800075c8 <.L105>:
800075c8:	02f101a3          	sb	a5,35(sp)
800075cc:	02314783          	lbu	a5,35(sp)
800075d0:	8b85                	andi	a5,a5,1
800075d2:	02f101a3          	sb	a5,35(sp)
    if (!is_clamped) {
800075d6:	02314783          	lbu	a5,35(sp)
800075da:	0017c793          	xori	a5,a5,1
800075de:	0ff7f793          	zext.b	a5,a5
800075e2:	cf81                	beqz	a5,800075fa <.L106>
        pid->integral += (pid->ki * error);
800075e4:	47b2                	lw	a5,12(sp)
800075e6:	67d8                	flw	fa4,12(a5)
800075e8:	47b2                	lw	a5,12(sp)
800075ea:	63d4                	flw	fa3,4(a5)
800075ec:	77a2                	flw	fa5,40(sp)
800075ee:	10f6f7d3          	fmul.s	fa5,fa3,fa5
800075f2:	00f777d3          	fadd.s	fa5,fa4,fa5
800075f6:	47b2                	lw	a5,12(sp)
800075f8:	e7dc                	fsw	fa5,12(a5)

800075fa <.L106>:
    if (pid->integral > pid->integral_limit) pid->integral = pid->integral_limit;
800075fa:	47b2                	lw	a5,12(sp)
800075fc:	67d8                	flw	fa4,12(a5)
800075fe:	47b2                	lw	a5,12(sp)
80007600:	6b9c                	flw	fa5,16(a5)
80007602:	a0e797d3          	flt.s	a5,fa5,fa4
80007606:	e391                	bnez	a5,8000760a <.L118>
80007608:	a029                	j	80007612 <.L107>

8000760a <.L118>:
8000760a:	47b2                	lw	a5,12(sp)
8000760c:	6b9c                	flw	fa5,16(a5)
8000760e:	47b2                	lw	a5,12(sp)
80007610:	e7dc                	fsw	fa5,12(a5)

80007612 <.L107>:
    if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
80007612:	47b2                	lw	a5,12(sp)
80007614:	67d8                	flw	fa4,12(a5)
80007616:	47b2                	lw	a5,12(sp)
80007618:	6b9c                	flw	fa5,16(a5)
8000761a:	20f797d3          	fneg.s	fa5,fa5
8000761e:	a0f717d3          	flt.s	a5,fa4,fa5
80007622:	e391                	bnez	a5,80007626 <.L119>
80007624:	a039                	j	80007632 <.L109>

80007626 <.L119>:
80007626:	47b2                	lw	a5,12(sp)
80007628:	6b9c                	flw	fa5,16(a5)
8000762a:	20f797d3          	fneg.s	fa5,fa5
8000762e:	47b2                	lw	a5,12(sp)
80007630:	e7dc                	fsw	fa5,12(a5)

80007632 <.L109>:
    float d_out = pid->kd * (error - pid->last_error);
80007632:	47b2                	lw	a5,12(sp)
80007634:	6798                	flw	fa4,8(a5)
80007636:	47b2                	lw	a5,12(sp)
80007638:	6f9c                	flw	fa5,24(a5)
8000763a:	76a2                	flw	fa3,40(sp)
8000763c:	08f6f7d3          	fsub.s	fa5,fa3,fa5
80007640:	10f777d3          	fmul.s	fa5,fa4,fa5
80007644:	ee3e                	fsw	fa5,28(sp)
    pid->last_error = error;
80007646:	47b2                	lw	a5,12(sp)
80007648:	77a2                	flw	fa5,40(sp)
8000764a:	ef9c                	fsw	fa5,24(a5)
    float output = p_out + pid->integral + d_out;
8000764c:	47b2                	lw	a5,12(sp)
8000764e:	67d8                	flw	fa4,12(a5)
80007650:	7792                	flw	fa5,36(sp)
80007652:	00f777d3          	fadd.s	fa5,fa4,fa5
80007656:	6772                	flw	fa4,28(sp)
80007658:	00f777d3          	fadd.s	fa5,fa4,fa5
8000765c:	f63e                	fsw	fa5,44(sp)
    if (output > pid->output_limit)  output = pid->output_limit;
8000765e:	47b2                	lw	a5,12(sp)
80007660:	6bdc                	flw	fa5,20(a5)
80007662:	7732                	flw	fa4,44(sp)
80007664:	a0e797d3          	flt.s	a5,fa5,fa4
80007668:	e391                	bnez	a5,8000766c <.L120>
8000766a:	a021                	j	80007672 <.L111>

8000766c <.L120>:
8000766c:	47b2                	lw	a5,12(sp)
8000766e:	6bdc                	flw	fa5,20(a5)
80007670:	f63e                	fsw	fa5,44(sp)

80007672 <.L111>:
    if (output < -pid->output_limit) output = -pid->output_limit;
80007672:	47b2                	lw	a5,12(sp)
80007674:	6bdc                	flw	fa5,20(a5)
80007676:	20f797d3          	fneg.s	fa5,fa5
8000767a:	7732                	flw	fa4,44(sp)
8000767c:	a0f717d3          	flt.s	a5,fa4,fa5
80007680:	e391                	bnez	a5,80007684 <.L121>
80007682:	a031                	j	8000768e <.L113>

80007684 <.L121>:
80007684:	47b2                	lw	a5,12(sp)
80007686:	6bdc                	flw	fa5,20(a5)
80007688:	20f797d3          	fneg.s	fa5,fa5
8000768c:	f63e                	fsw	fa5,44(sp)

8000768e <.L113>:
    pid->last_output = output;
8000768e:	47b2                	lw	a5,12(sp)
80007690:	77b2                	flw	fa5,44(sp)
80007692:	efdc                	fsw	fa5,28(a5)
    return output;
80007694:	77b2                	flw	fa5,44(sp)
}
80007696:	20f78553          	fmv.s	fa0,fa5
8000769a:	6145                	addi	sp,sp,48
8000769c:	8082                	ret

Disassembly of section .text.main:

8000769e <main>:

float BOC_angle;

int main(void)
{
8000769e:	7159                	addi	sp,sp,-112
800076a0:	d686                	sw	ra,108(sp)
800076a2:	d4a2                	sw	s0,104(sp)
800076a4:	d2a6                	sw	s1,100(sp)
800076a6:	d0ca                	sw	s2,96(sp)
800076a8:	cece                	sw	s3,92(sp)
800076aa:	ccd2                	sw	s4,88(sp)
800076ac:	cad6                	sw	s5,84(sp)
    board_init();
800076ae:	19d000ef          	jal	8000804a <board_init>
    init_pwm_pins(MOTOR_PWM); 
800076b2:	f0424537          	lui	a0,0xf0424
800076b6:	441000ef          	jal	800082f6 <init_pwm_pins>
    init_adc_bldc_pins();
800076ba:	2f99                	jal	80007e10 <init_adc_bldc_pins>
    adc_init();
800076bc:	f58fc0ef          	jal	80003e14 <adc_init>
    qei_init();
800076c0:	330d                	jal	800073e2 <qei_init>
    
    bdc_pwm_init(20000);
800076c2:	6795                	lui	a5,0x5
800076c4:	e2078513          	addi	a0,a5,-480 # 4e20 <__HEAPSIZE__+0xe20>
800076c8:	963fc0ef          	jal	8000402a <bdc_pwm_init>
    bdc_set_duty(0.0f);     
800076cc:	f0000553          	fmv.w.x	fa0,zero
800076d0:	ba9fc0ef          	jal	80004278 <bdc_set_duty>
    board_delay_ms(50); 
800076d4:	03200513          	li	a0,50
800076d8:	18f000ef          	jal	80008066 <board_delay_ms>
    
    motor_adc_midpoint();
800076dc:	847fc0ef          	jal	80003f22 <motor_adc_midpoint>

    speed_pid.integral = 0.0f;
800076e0:	012007b7          	lui	a5,0x1200
800076e4:	00078793          	mv	a5,a5
800076e8:	0007a623          	sw	zero,12(a5) # 120000c <speed_pid+0xc>
    speed_pid.last_error = 0.0f;
800076ec:	012007b7          	lui	a5,0x1200
800076f0:	00078793          	mv	a5,a5
800076f4:	0007ac23          	sw	zero,24(a5) # 1200018 <speed_pid+0x18>
    speed_pid.last_output = 0.0f;
800076f8:	012007b7          	lui	a5,0x1200
800076fc:	00078793          	mv	a5,a5
80007700:	0007ae23          	sw	zero,28(a5) # 120001c <speed_pid+0x1c>
80007704:	03a00793          	li	a5,58
80007708:	d63e                	sw	a5,44(sp)
8000770a:	4785                	li	a5,1
8000770c:	d43e                	sw	a5,40(sp)
8000770e:	e40007b7          	lui	a5,0xe4000
80007712:	d23e                	sw	a5,36(sp)
80007714:	57b2                	lw	a5,44(sp)
80007716:	d03e                	sw	a5,32(sp)
80007718:	57a2                	lw	a5,40(sp)
8000771a:	ce3e                	sw	a5,28(sp)

8000771c <.LBB41>:
            HPM_PLIC_PRIORITY_OFFSET + ((irq-1) << HPM_PLIC_PRIORITY_SHIFT_PER_SOURCE));
8000771c:	5782                	lw	a5,32(sp)
8000771e:	17fd                	addi	a5,a5,-1 # e3ffffff <__FLASH_segment_end__+0x62ffffff>
80007720:	00279713          	slli	a4,a5,0x2
80007724:	5792                	lw	a5,36(sp)
80007726:	97ba                	add	a5,a5,a4
80007728:	0791                	addi	a5,a5,4
    volatile uint32_t *priority_ptr = (volatile uint32_t *)(base +
8000772a:	cc3e                	sw	a5,24(sp)
    *priority_ptr = priority;
8000772c:	47e2                	lw	a5,24(sp)
8000772e:	4772                	lw	a4,28(sp)
80007730:	c398                	sw	a4,0(a5)
}
80007732:	0001                	nop

80007734 <.LBE43>:
}
80007734:	0001                	nop
80007736:	c482                	sw	zero,72(sp)
80007738:	03a00793          	li	a5,58
8000773c:	c2be                	sw	a5,68(sp)
8000773e:	e40007b7          	lui	a5,0xe4000
80007742:	c0be                	sw	a5,64(sp)
80007744:	47a6                	lw	a5,72(sp)
80007746:	de3e                	sw	a5,60(sp)
80007748:	4796                	lw	a5,68(sp)
8000774a:	dc3e                	sw	a5,56(sp)

8000774c <.LBB45>:
            (target << HPM_PLIC_ENABLE_SHIFT_PER_TARGET) +
8000774c:	57f2                	lw	a5,60(sp)
8000774e:	00779713          	slli	a4,a5,0x7
            HPM_PLIC_ENABLE_OFFSET +
80007752:	4786                	lw	a5,64(sp)
80007754:	973e                	add	a4,a4,a5
            ((irq >> 5) << 2));
80007756:	57e2                	lw	a5,56(sp)
80007758:	8395                	srli	a5,a5,0x5
8000775a:	078a                	slli	a5,a5,0x2
            (target << HPM_PLIC_ENABLE_SHIFT_PER_TARGET) +
8000775c:	973e                	add	a4,a4,a5
8000775e:	6789                	lui	a5,0x2
80007760:	97ba                	add	a5,a5,a4
    volatile uint32_t *current_ptr = (volatile uint32_t *)(base +
80007762:	da3e                	sw	a5,52(sp)
    uint32_t current = *current_ptr;
80007764:	57d2                	lw	a5,52(sp)
80007766:	439c                	lw	a5,0(a5)
80007768:	d83e                	sw	a5,48(sp)
    current = current | (1 << (irq & 0x1F));
8000776a:	57e2                	lw	a5,56(sp)
8000776c:	8bfd                	andi	a5,a5,31
8000776e:	4705                	li	a4,1
80007770:	00f717b3          	sll	a5,a4,a5
80007774:	873e                	mv	a4,a5
80007776:	57c2                	lw	a5,48(sp)
80007778:	8fd9                	or	a5,a5,a4
8000777a:	d83e                	sw	a5,48(sp)
    *current_ptr = current;
8000777c:	57d2                	lw	a5,52(sp)
8000777e:	5742                	lw	a4,48(sp)
80007780:	c398                	sw	a4,0(a5)
}
80007782:	0001                	nop

80007784 <.LBE47>:
}
80007784:	0001                	nop

80007786 <.LBE45>:

    intc_m_enable_irq_with_priority(BOARD_BLDC_ADC_IRQn, 1);
    float final_target_speed = -25.0f; 
80007786:	93c1a787          	flw	fa5,-1732(gp) # 800031d4 <.LC15>
8000778a:	e6be                	fsw	fa5,76(sp)
    target_speed_rad_s = 0.0f;
8000778c:	012007b7          	lui	a5,0x1200
80007790:	0407a623          	sw	zero,76(a5) # 120004c <target_speed_rad_s>

80007794 <.L148>:

    while (1) {
        if (!motor_fault) {
80007794:	012007b7          	lui	a5,0x1200
80007798:	07a7c783          	lbu	a5,122(a5) # 120007a <motor_fault>
8000779c:	0ff7f793          	zext.b	a5,a5
800077a0:	0017c793          	xori	a5,a5,1
800077a4:	0ff7f793          	zext.b	a5,a5
800077a8:	cb81                	beqz	a5,800077b8 <.L145>
            ramp_target_speed(final_target_speed, 0.5f);
800077aa:	9401a787          	flw	fa5,-1728(gp) # 800031d8 <.LC16>
800077ae:	20f785d3          	fmv.s	fa1,fa5
800077b2:	6536                	flw	fa0,76(sp)
800077b4:	c21fc0ef          	jal	800043d4 <ramp_target_speed>

800077b8 <.L145>:
        }
        BOC_angle = get_motor_angle();
800077b8:	3959                	jal	8000744e <get_motor_angle>
800077ba:	20a507d3          	fmv.s	fa5,fa0
800077be:	012007b7          	lui	a5,0x1200
800077c2:	06f7a827          	fsw	fa5,112(a5) # 1200070 <BOC_angle>
        
        if (motor_fault) 
800077c6:	012007b7          	lui	a5,0x1200
800077ca:	07a7c783          	lbu	a5,122(a5) # 120007a <motor_fault>
800077ce:	0ff7f793          	zext.b	a5,a5
800077d2:	c791                	beqz	a5,800077de <.L146>
        {
            printf("FAULT: Overcurrent Detected! System Locked.\n");
800077d4:	8c818513          	addi	a0,gp,-1848 # 80003160 <.LC17>
800077d8:	a41fe0ef          	jal	80006218 <printf>
800077dc:	a0ad                	j	80007846 <.L147>

800077de <.L146>:
        } 
        else
        {
            printf("%f, %f, %f,%f\n",BOC_angle, motor_speed_rad_s, target_speed_rad_s, current_duty);              
800077de:	012007b7          	lui	a5,0x1200
800077e2:	0707a787          	flw	fa5,112(a5) # 1200070 <BOC_angle>
800077e6:	20f78553          	fmv.s	fa0,fa5
800077ea:	c94fe0ef          	jal	80005c7e <__extendsfdf2>
800077ee:	842a                	mv	s0,a0
800077f0:	84ae                	mv	s1,a1
800077f2:	012007b7          	lui	a5,0x1200
800077f6:	0507a787          	flw	fa5,80(a5) # 1200050 <motor_speed_rad_s>
800077fa:	20f78553          	fmv.s	fa0,fa5
800077fe:	c80fe0ef          	jal	80005c7e <__extendsfdf2>
80007802:	892a                	mv	s2,a0
80007804:	89ae                	mv	s3,a1
80007806:	012007b7          	lui	a5,0x1200
8000780a:	04c7a787          	flw	fa5,76(a5) # 120004c <target_speed_rad_s>
8000780e:	20f78553          	fmv.s	fa0,fa5
80007812:	c6cfe0ef          	jal	80005c7e <__extendsfdf2>
80007816:	8a2a                	mv	s4,a0
80007818:	8aae                	mv	s5,a1
8000781a:	012007b7          	lui	a5,0x1200
8000781e:	0647a787          	flw	fa5,100(a5) # 1200064 <current_duty>
80007822:	20f78553          	fmv.s	fa0,fa5
80007826:	c58fe0ef          	jal	80005c7e <__extendsfdf2>
8000782a:	872a                	mv	a4,a0
8000782c:	87ae                	mv	a5,a1
8000782e:	c03a                	sw	a4,0(sp)
80007830:	c23e                	sw	a5,4(sp)
80007832:	8852                	mv	a6,s4
80007834:	88d6                	mv	a7,s5
80007836:	874a                	mv	a4,s2
80007838:	87ce                	mv	a5,s3
8000783a:	8622                	mv	a2,s0
8000783c:	86a6                	mv	a3,s1
8000783e:	8f818513          	addi	a0,gp,-1800 # 80003190 <.LC18>
80007842:	9d7fe0ef          	jal	80006218 <printf>

80007846 <.L147>:
        }
        board_delay_ms(100);
80007846:	06400513          	li	a0,100
8000784a:	01d000ef          	jal	80008066 <board_delay_ms>
        if (!motor_fault) {
8000784e:	b799                	j	80007794 <.L148>

Disassembly of section .text.reset_handler:

80007850 <reset_handler>:
        ;
    }
}

__attribute__((weak)) void reset_handler(void)
{
80007850:	1141                	addi	sp,sp,-16
80007852:	c606                	sw	ra,12(sp)
    fencei();
80007854:	0000100f          	fence.i

    /* Call platform specific hardware initialization */
    system_init();
80007858:	cdffc0ef          	jal	80004536 <system_init>

    /* Entry function */
    MAIN_ENTRY();
8000785c:	3589                	jal	8000769e <main>
}
8000785e:	0001                	nop
80007860:	40b2                	lw	ra,12(sp)
80007862:	0141                	addi	sp,sp,16
80007864:	8082                	ret

Disassembly of section .text._init:

80007866 <_init>:
__attribute__((weak)) void *__dso_handle = (void *) &__dso_handle;
#endif

__attribute__((weak)) void _init(void)
{
}
80007866:	0001                	nop
80007868:	8082                	ret

Disassembly of section .text.mchtmr_isr:

8000786a <mchtmr_isr>:
}
8000786a:	0001                	nop
8000786c:	8082                	ret

Disassembly of section .text.swi_isr:

8000786e <swi_isr>:
}
8000786e:	0001                	nop
80007870:	8082                	ret

Disassembly of section .text.exception_handler:

80007872 <exception_handler>:

__attribute__((weak)) long exception_handler(long cause, long epc)
{
80007872:	1141                	addi	sp,sp,-16
80007874:	c62a                	sw	a0,12(sp)
80007876:	c42e                	sw	a1,8(sp)
    switch (cause) {
80007878:	4732                	lw	a4,12(sp)
8000787a:	47bd                	li	a5,15
8000787c:	00e7ea63          	bltu	a5,a4,80007890 <.L23>
80007880:	47b2                	lw	a5,12(sp)
80007882:	00279713          	slli	a4,a5,0x2
80007886:	94418793          	addi	a5,gp,-1724 # 800031dc <.L7>
8000788a:	97ba                	add	a5,a5,a4
8000788c:	439c                	lw	a5,0(a5)
8000788e:	8782                	jr	a5

80007890 <.L23>:
    case MCAUSE_LOAD_PAGE_FAULT:
        break;
    case MCAUSE_STORE_AMO_PAGE_FAULT:
        break;
    default:
        break;
80007890:	0001                	nop
    }
    /* Unhandled Trap */
    return epc;
80007892:	47a2                	lw	a5,8(sp)
}
80007894:	853e                	mv	a0,a5
80007896:	0141                	addi	sp,sp,16
80007898:	8082                	ret

Disassembly of section .text.enable_plic_feature:

8000789a <enable_plic_feature>:
{
8000789a:	1141                	addi	sp,sp,-16
    uint32_t plic_feature = 0;
8000789c:	c602                	sw	zero,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_VECTORED_MODE;
8000789e:	47b2                	lw	a5,12(sp)
800078a0:	0027e793          	ori	a5,a5,2
800078a4:	c63e                	sw	a5,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_PREEMPTIVE_PRIORITY_IRQ;
800078a6:	47b2                	lw	a5,12(sp)
800078a8:	0017e793          	ori	a5,a5,1
800078ac:	c63e                	sw	a5,12(sp)
800078ae:	e40007b7          	lui	a5,0xe4000
800078b2:	c43e                	sw	a5,8(sp)
800078b4:	47b2                	lw	a5,12(sp)
800078b6:	c23e                	sw	a5,4(sp)

800078b8 <.LBB14>:
    *(volatile uint32_t *)(base + HPM_PLIC_FEATURE_OFFSET) = feature;
800078b8:	47a2                	lw	a5,8(sp)
800078ba:	4712                	lw	a4,4(sp)
800078bc:	c398                	sw	a4,0(a5)
}
800078be:	0001                	nop

800078c0 <.LBE14>:
}
800078c0:	0001                	nop
800078c2:	0141                	addi	sp,sp,16
800078c4:	8082                	ret

Disassembly of section .text.sysctl_clock_target_is_busy:

800078c6 <sysctl_clock_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] clock target clock
 * @return true if target clock is busy
 */
static inline bool sysctl_clock_target_is_busy(SYSCTL_Type *ptr, uint32_t clock)
{
800078c6:	1141                	addi	sp,sp,-16
800078c8:	c62a                	sw	a0,12(sp)
800078ca:	c42e                	sw	a1,8(sp)
    return ptr->CLOCK[clock] & SYSCTL_CLOCK_LOC_BUSY_MASK;
800078cc:	4732                	lw	a4,12(sp)
800078ce:	47a2                	lw	a5,8(sp)
800078d0:	60078793          	addi	a5,a5,1536 # e4000600 <__FLASH_segment_end__+0x63000600>
800078d4:	078a                	slli	a5,a5,0x2
800078d6:	97ba                	add	a5,a5,a4
800078d8:	4398                	lw	a4,0(a5)
800078da:	400007b7          	lui	a5,0x40000
800078de:	8ff9                	and	a5,a5,a4
800078e0:	00f037b3          	snez	a5,a5
800078e4:	0ff7f793          	zext.b	a5,a5
}
800078e8:	853e                	mv	a0,a5
800078ea:	0141                	addi	sp,sp,16
800078ec:	8082                	ret

Disassembly of section .text.sysctl_enable_group_resource:

800078ee <sysctl_enable_group_resource>:
{
800078ee:	7179                	addi	sp,sp,-48
800078f0:	d606                	sw	ra,44(sp)
800078f2:	c62a                	sw	a0,12(sp)
800078f4:	87ae                	mv	a5,a1
800078f6:	8736                	mv	a4,a3
800078f8:	00f105a3          	sb	a5,11(sp)
800078fc:	87b2                	mv	a5,a2
800078fe:	00f11423          	sh	a5,8(sp)
80007902:	87ba                	mv	a5,a4
80007904:	00f10523          	sb	a5,10(sp)
    if (linkable_resource < sysctl_resource_linkable_start) {
80007908:	00815703          	lhu	a4,8(sp)
8000790c:	0ff00793          	li	a5,255
80007910:	00e7e463          	bltu	a5,a4,80007918 <.L59>
        return status_invalid_argument;
80007914:	4789                	li	a5,2
80007916:	a8e5                	j	80007a0e <.L60>

80007918 <.L59>:
    index = (linkable_resource - sysctl_resource_linkable_start) / 32;
80007918:	00815783          	lhu	a5,8(sp)
8000791c:	f0078793          	addi	a5,a5,-256 # 3fffff00 <_extram_size+0x3dffff00>
80007920:	41f7d713          	srai	a4,a5,0x1f
80007924:	8b7d                	andi	a4,a4,31
80007926:	97ba                	add	a5,a5,a4
80007928:	8795                	srai	a5,a5,0x5
8000792a:	ce3e                	sw	a5,28(sp)
    offset = (linkable_resource - sysctl_resource_linkable_start) % 32;
8000792c:	00815783          	lhu	a5,8(sp)
80007930:	f0078713          	addi	a4,a5,-256
80007934:	41f75793          	srai	a5,a4,0x1f
80007938:	83ed                	srli	a5,a5,0x1b
8000793a:	973e                	add	a4,a4,a5
8000793c:	8b7d                	andi	a4,a4,31
8000793e:	40f707b3          	sub	a5,a4,a5
80007942:	cc3e                	sw	a5,24(sp)
    switch (group) {
80007944:	00b14783          	lbu	a5,11(sp)
80007948:	c789                	beqz	a5,80007952 <.L61>
8000794a:	4705                	li	a4,1
8000794c:	04e78f63          	beq	a5,a4,800079aa <.L62>
80007950:	a84d                	j	80007a02 <.L73>

80007952 <.L61>:
        ptr->GROUP0[index].VALUE = (ptr->GROUP0[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
80007952:	4732                	lw	a4,12(sp)
80007954:	47f2                	lw	a5,28(sp)
80007956:	08078793          	addi	a5,a5,128
8000795a:	0792                	slli	a5,a5,0x4
8000795c:	97ba                	add	a5,a5,a4
8000795e:	4398                	lw	a4,0(a5)
80007960:	47e2                	lw	a5,24(sp)
80007962:	4685                	li	a3,1
80007964:	00f697b3          	sll	a5,a3,a5
80007968:	fff7c793          	not	a5,a5
8000796c:	8f7d                	and	a4,a4,a5
8000796e:	00a14783          	lbu	a5,10(sp)
80007972:	c791                	beqz	a5,8000797e <.L64>
80007974:	47e2                	lw	a5,24(sp)
80007976:	4685                	li	a3,1
80007978:	00f697b3          	sll	a5,a3,a5
8000797c:	a011                	j	80007980 <.L65>

8000797e <.L64>:
8000797e:	4781                	li	a5,0

80007980 <.L65>:
80007980:	8f5d                	or	a4,a4,a5
80007982:	46b2                	lw	a3,12(sp)
80007984:	47f2                	lw	a5,28(sp)
80007986:	08078793          	addi	a5,a5,128
8000798a:	0792                	slli	a5,a5,0x4
8000798c:	97b6                	add	a5,a5,a3
8000798e:	c398                	sw	a4,0(a5)
        if (enable) {
80007990:	00a14783          	lbu	a5,10(sp)
80007994:	cbad                	beqz	a5,80007a06 <.L74>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
80007996:	0001                	nop

80007998 <.L67>:
80007998:	00815783          	lhu	a5,8(sp)
8000799c:	85be                	mv	a1,a5
8000799e:	4532                	lw	a0,12(sp)
800079a0:	bedfc0ef          	jal	8000458c <sysctl_resource_target_is_busy>
800079a4:	87aa                	mv	a5,a0
800079a6:	fbed                	bnez	a5,80007998 <.L67>
        break;
800079a8:	a8b9                	j	80007a06 <.L74>

800079aa <.L62>:
        ptr->GROUP1[index].VALUE = (ptr->GROUP1[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
800079aa:	4732                	lw	a4,12(sp)
800079ac:	47f2                	lw	a5,28(sp)
800079ae:	08478793          	addi	a5,a5,132
800079b2:	0792                	slli	a5,a5,0x4
800079b4:	97ba                	add	a5,a5,a4
800079b6:	4398                	lw	a4,0(a5)
800079b8:	47e2                	lw	a5,24(sp)
800079ba:	4685                	li	a3,1
800079bc:	00f697b3          	sll	a5,a3,a5
800079c0:	fff7c793          	not	a5,a5
800079c4:	8f7d                	and	a4,a4,a5
800079c6:	00a14783          	lbu	a5,10(sp)
800079ca:	c791                	beqz	a5,800079d6 <.L69>
800079cc:	47e2                	lw	a5,24(sp)
800079ce:	4685                	li	a3,1
800079d0:	00f697b3          	sll	a5,a3,a5
800079d4:	a011                	j	800079d8 <.L70>

800079d6 <.L69>:
800079d6:	4781                	li	a5,0

800079d8 <.L70>:
800079d8:	8f5d                	or	a4,a4,a5
800079da:	46b2                	lw	a3,12(sp)
800079dc:	47f2                	lw	a5,28(sp)
800079de:	08478793          	addi	a5,a5,132
800079e2:	0792                	slli	a5,a5,0x4
800079e4:	97b6                	add	a5,a5,a3
800079e6:	c398                	sw	a4,0(a5)
        if (enable) {
800079e8:	00a14783          	lbu	a5,10(sp)
800079ec:	cf99                	beqz	a5,80007a0a <.L75>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
800079ee:	0001                	nop

800079f0 <.L72>:
800079f0:	00815783          	lhu	a5,8(sp)
800079f4:	85be                	mv	a1,a5
800079f6:	4532                	lw	a0,12(sp)
800079f8:	b95fc0ef          	jal	8000458c <sysctl_resource_target_is_busy>
800079fc:	87aa                	mv	a5,a0
800079fe:	fbed                	bnez	a5,800079f0 <.L72>
        break;
80007a00:	a029                	j	80007a0a <.L75>

80007a02 <.L73>:
        return status_invalid_argument;
80007a02:	4789                	li	a5,2
80007a04:	a029                	j	80007a0e <.L60>

80007a06 <.L74>:
        break;
80007a06:	0001                	nop
80007a08:	a011                	j	80007a0c <.L68>

80007a0a <.L75>:
        break;
80007a0a:	0001                	nop

80007a0c <.L68>:
    return status_success;
80007a0c:	4781                	li	a5,0

80007a0e <.L60>:
}
80007a0e:	853e                	mv	a0,a5
80007a10:	50b2                	lw	ra,44(sp)
80007a12:	6145                	addi	sp,sp,48
80007a14:	8082                	ret

Disassembly of section .text.clock_get_frequency:

80007a16 <clock_get_frequency>:
{
80007a16:	7179                	addi	sp,sp,-48
80007a18:	d606                	sw	ra,44(sp)
80007a1a:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80007a1c:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80007a1e:	47b2                	lw	a5,12(sp)
80007a20:	83a1                	srli	a5,a5,0x8
80007a22:	0ff7f793          	zext.b	a5,a5
80007a26:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
80007a28:	47b2                	lw	a5,12(sp)
80007a2a:	0ff7f793          	zext.b	a5,a5
80007a2e:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
80007a30:	4762                	lw	a4,24(sp)
80007a32:	47b5                	li	a5,13
80007a34:	0ae7e363          	bltu	a5,a4,80007ada <.L16>
80007a38:	47e2                	lw	a5,24(sp)
80007a3a:	00279713          	slli	a4,a5,0x2
80007a3e:	99418793          	addi	a5,gp,-1644 # 8000322c <.L18>
80007a42:	97ba                	add	a5,a5,a4
80007a44:	439c                	lw	a5,0(a5)
80007a46:	8782                	jr	a5

80007a48 <.L31>:
        clk_freq = get_frequency_for_ip_in_common_group((clock_node_t) node_or_instance);
80007a48:	47d2                	lw	a5,20(sp)
80007a4a:	0ff7f793          	zext.b	a5,a5
80007a4e:	853e                	mv	a0,a5
80007a50:	d23fc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007a54:	ce2a                	sw	a0,28(sp)
        break;
80007a56:	a061                	j	80007ade <.L32>

80007a58 <.L30>:
        clk_freq = get_frequency_for_adc(node_or_instance);
80007a58:	4552                	lw	a0,20(sp)
80007a5a:	2079                	jal	80007ae8 <.LFE150>
80007a5c:	ce2a                	sw	a0,28(sp)
        break;
80007a5e:	a041                	j	80007ade <.L32>

80007a60 <.L29>:
        clk_freq = get_frequency_for_i2s(node_or_instance);
80007a60:	4552                	lw	a0,20(sp)
80007a62:	d7dfc0ef          	jal	800047de <get_frequency_for_i2s>
80007a66:	ce2a                	sw	a0,28(sp)
        break;
80007a68:	a89d                	j	80007ade <.L32>

80007a6a <.L28>:
        clk_freq = get_frequency_for_ewdg(node_or_instance);
80007a6a:	4552                	lw	a0,20(sp)
80007a6c:	2231                	jal	80007b78 <get_frequency_for_ewdg>
80007a6e:	ce2a                	sw	a0,28(sp)
        break;
80007a70:	a0bd                	j	80007ade <.L32>

80007a72 <.L21>:
        clk_freq = get_frequency_for_pewdg();
80007a72:	2a2d                	jal	80007bac <get_frequency_for_pewdg>
80007a74:	ce2a                	sw	a0,28(sp)
        break;
80007a76:	a0a5                	j	80007ade <.L32>

80007a78 <.L22>:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
80007a78:	016e37b7          	lui	a5,0x16e3
80007a7c:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80007a80:	ce3e                	sw	a5,28(sp)
        break;
80007a82:	a8b1                	j	80007ade <.L32>

80007a84 <.L27>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007a84:	4511                	li	a0,4
80007a86:	cedfc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007a8a:	ce2a                	sw	a0,28(sp)
        break;
80007a8c:	a889                	j	80007ade <.L32>

80007a8e <.L26>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axif);
80007a8e:	4515                	li	a0,5
80007a90:	ce3fc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007a94:	ce2a                	sw	a0,28(sp)
        break;
80007a96:	a0a1                	j	80007ade <.L32>

80007a98 <.L25>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axis);
80007a98:	4519                	li	a0,6
80007a9a:	cd9fc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007a9e:	ce2a                	sw	a0,28(sp)
        break;
80007aa0:	a83d                	j	80007ade <.L32>

80007aa2 <.L24>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axic);
80007aa2:	451d                	li	a0,7
80007aa4:	ccffc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007aa8:	ce2a                	sw	a0,28(sp)
        break;
80007aaa:	a815                	j	80007ade <.L32>

80007aac <.L23>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axin);
80007aac:	4521                	li	a0,8
80007aae:	cc5fc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007ab2:	ce2a                	sw	a0,28(sp)
        break;
80007ab4:	a02d                	j	80007ade <.L32>

80007ab6 <.L20>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu0);
80007ab6:	4501                	li	a0,0
80007ab8:	cbbfc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007abc:	ce2a                	sw	a0,28(sp)
        break;
80007abe:	a005                	j	80007ade <.L32>

80007ac0 <.L19>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu1);
80007ac0:	4509                	li	a0,2
80007ac2:	cb1fc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007ac6:	ce2a                	sw	a0,28(sp)
        break;
80007ac8:	a819                	j	80007ade <.L32>

80007aca <.L17>:
        clk_freq = get_frequency_for_source((clock_source_t) node_or_instance);
80007aca:	47d2                	lw	a5,20(sp)
80007acc:	0ff7f793          	zext.b	a5,a5
80007ad0:	853e                	mv	a0,a5
80007ad2:	bf3fc0ef          	jal	800046c4 <get_frequency_for_source>
80007ad6:	ce2a                	sw	a0,28(sp)
        break;
80007ad8:	a019                	j	80007ade <.L32>

80007ada <.L16>:
        clk_freq = 0UL;
80007ada:	ce02                	sw	zero,28(sp)
        break;
80007adc:	0001                	nop

80007ade <.L32>:
    return clk_freq;
80007ade:	47f2                	lw	a5,28(sp)
}
80007ae0:	853e                	mv	a0,a5
80007ae2:	50b2                	lw	ra,44(sp)
80007ae4:	6145                	addi	sp,sp,48
80007ae6:	8082                	ret

Disassembly of section .text.get_frequency_for_adc:

80007ae8 <get_frequency_for_adc>:
{
80007ae8:	7179                	addi	sp,sp,-48
80007aea:	d606                	sw	ra,44(sp)
80007aec:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80007aee:	ce02                	sw	zero,28(sp)
    bool is_mux_valid = false;
80007af0:	00010da3          	sb	zero,27(sp)
    clock_node_t node = clock_node_end;
80007af4:	04f00793          	li	a5,79
80007af8:	00f10d23          	sb	a5,26(sp)
    if (instance < ADC_INSTANCE_NUM) {
80007afc:	4732                	lw	a4,12(sp)
80007afe:	478d                	li	a5,3
80007b00:	02e7ec63          	bltu	a5,a4,80007b38 <.L51>

80007b04 <.LBB7>:
        uint32_t mux_in_reg = SYSCTL_ADCCLK_MUX_GET(HPM_SYSCTL->ADCCLK[instance]);
80007b04:	f4000737          	lui	a4,0xf4000
80007b08:	47b2                	lw	a5,12(sp)
80007b0a:	70078793          	addi	a5,a5,1792
80007b0e:	078a                	slli	a5,a5,0x2
80007b10:	97ba                	add	a5,a5,a4
80007b12:	439c                	lw	a5,0(a5)
80007b14:	83a1                	srli	a5,a5,0x8
80007b16:	8b85                	andi	a5,a5,1
80007b18:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg < ARRAY_SIZE(s_adc_clk_mux_node)) {
80007b1a:	4752                	lw	a4,20(sp)
80007b1c:	4785                	li	a5,1
80007b1e:	00e7ed63          	bltu	a5,a4,80007b38 <.L51>
            node = s_adc_clk_mux_node[mux_in_reg];
80007b22:	cbc18713          	addi	a4,gp,-836 # 80003554 <s_adc_clk_mux_node>
80007b26:	47d2                	lw	a5,20(sp)
80007b28:	97ba                	add	a5,a5,a4
80007b2a:	0007c783          	lbu	a5,0(a5)
80007b2e:	00f10d23          	sb	a5,26(sp)
            is_mux_valid = true;
80007b32:	4785                	li	a5,1
80007b34:	00f10da3          	sb	a5,27(sp)

80007b38 <.L51>:
    if (is_mux_valid) {
80007b38:	01b14783          	lbu	a5,27(sp)
80007b3c:	cb8d                	beqz	a5,80007b6e <.L52>
        if (node == clock_node_ahb0) {
80007b3e:	01a14703          	lbu	a4,26(sp)
80007b42:	4791                	li	a5,4
80007b44:	00f71763          	bne	a4,a5,80007b52 <.L53>
            clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007b48:	4511                	li	a0,4
80007b4a:	c29fc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007b4e:	ce2a                	sw	a0,28(sp)
80007b50:	a839                	j	80007b6e <.L52>

80007b52 <.L53>:
            node += instance;
80007b52:	47b2                	lw	a5,12(sp)
80007b54:	0ff7f793          	zext.b	a5,a5
80007b58:	01a14703          	lbu	a4,26(sp)
80007b5c:	97ba                	add	a5,a5,a4
80007b5e:	00f10d23          	sb	a5,26(sp)
            clk_freq = get_frequency_for_ip_in_common_group(node);
80007b62:	01a14783          	lbu	a5,26(sp)
80007b66:	853e                	mv	a0,a5
80007b68:	c0bfc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007b6c:	ce2a                	sw	a0,28(sp)

80007b6e <.L52>:
    return clk_freq;
80007b6e:	47f2                	lw	a5,28(sp)
}
80007b70:	853e                	mv	a0,a5
80007b72:	50b2                	lw	ra,44(sp)
80007b74:	6145                	addi	sp,sp,48
80007b76:	8082                	ret

Disassembly of section .text.get_frequency_for_ewdg:

80007b78 <get_frequency_for_ewdg>:
{
80007b78:	7179                	addi	sp,sp,-48
80007b7a:	d606                	sw	ra,44(sp)
80007b7c:	c62a                	sw	a0,12(sp)
    if (EWDG_CTRL0_CLK_SEL_GET(s_wdgs[instance]->CTRL0) == 0) {
80007b7e:	98418713          	addi	a4,gp,-1660 # 8000321c <s_wdgs>
80007b82:	47b2                	lw	a5,12(sp)
80007b84:	078a                	slli	a5,a5,0x2
80007b86:	97ba                	add	a5,a5,a4
80007b88:	439c                	lw	a5,0(a5)
80007b8a:	4398                	lw	a4,0(a5)
80007b8c:	200007b7          	lui	a5,0x20000
80007b90:	8ff9                	and	a5,a5,a4
80007b92:	e791                	bnez	a5,80007b9e <.L62>
        freq_in_hz = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007b94:	4511                	li	a0,4
80007b96:	bddfc0ef          	jal	80004772 <get_frequency_for_ip_in_common_group>
80007b9a:	ce2a                	sw	a0,28(sp)
80007b9c:	a019                	j	80007ba2 <.L63>

80007b9e <.L62>:
        freq_in_hz = FREQ_32KHz;
80007b9e:	67a1                	lui	a5,0x8
80007ba0:	ce3e                	sw	a5,28(sp)

80007ba2 <.L63>:
    return freq_in_hz;
80007ba2:	47f2                	lw	a5,28(sp)
}
80007ba4:	853e                	mv	a0,a5
80007ba6:	50b2                	lw	ra,44(sp)
80007ba8:	6145                	addi	sp,sp,48
80007baa:	8082                	ret

Disassembly of section .text.get_frequency_for_pewdg:

80007bac <get_frequency_for_pewdg>:
{
80007bac:	1141                	addi	sp,sp,-16
    if (EWDG_CTRL0_CLK_SEL_GET(HPM_PEWDG->CTRL0) == 0) {
80007bae:	f41287b7          	lui	a5,0xf4128
80007bb2:	4398                	lw	a4,0(a5)
80007bb4:	200007b7          	lui	a5,0x20000
80007bb8:	8ff9                	and	a5,a5,a4
80007bba:	e799                	bnez	a5,80007bc8 <.L66>
        freq_in_hz = FREQ_PRESET1_OSC0_CLK0;
80007bbc:	016e37b7          	lui	a5,0x16e3
80007bc0:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80007bc4:	c63e                	sw	a5,12(sp)
80007bc6:	a019                	j	80007bcc <.L67>

80007bc8 <.L66>:
        freq_in_hz = FREQ_32KHz;
80007bc8:	67a1                	lui	a5,0x8
80007bca:	c63e                	sw	a5,12(sp)

80007bcc <.L67>:
    return freq_in_hz;
80007bcc:	47b2                	lw	a5,12(sp)
}
80007bce:	853e                	mv	a0,a5
80007bd0:	0141                	addi	sp,sp,16
80007bd2:	8082                	ret

Disassembly of section .text.clock_set_source_divider:

80007bd4 <clock_set_source_divider>:
{
80007bd4:	7179                	addi	sp,sp,-48
80007bd6:	d606                	sw	ra,44(sp)
80007bd8:	c62a                	sw	a0,12(sp)
80007bda:	87ae                	mv	a5,a1
80007bdc:	c232                	sw	a2,4(sp)
80007bde:	00f105a3          	sb	a5,11(sp)
    hpm_stat_t status = status_success;
80007be2:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80007be4:	47b2                	lw	a5,12(sp)
80007be6:	83a1                	srli	a5,a5,0x8
80007be8:	0ff7f793          	zext.b	a5,a5
80007bec:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
80007bee:	47b2                	lw	a5,12(sp)
80007bf0:	0ff7f793          	zext.b	a5,a5
80007bf4:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
80007bf6:	4762                	lw	a4,24(sp)
80007bf8:	47b5                	li	a5,13
80007bfa:	0ae7e563          	bltu	a5,a4,80007ca4 <.L129>
80007bfe:	47e2                	lw	a5,24(sp)
80007c00:	00279713          	slli	a4,a5,0x2
80007c04:	9ec18793          	addi	a5,gp,-1556 # 80003284 <.L131>
80007c08:	97ba                	add	a5,a5,a4
80007c0a:	439c                	lw	a5,0(a5)
80007c0c:	8782                	jr	a5

80007c0e <.L140>:
        if ((div < 1U) || (div > 256U)) {
80007c0e:	4792                	lw	a5,4(sp)
80007c10:	c791                	beqz	a5,80007c1c <.L141>
80007c12:	4712                	lw	a4,4(sp)
80007c14:	10000793          	li	a5,256
80007c18:	00e7f763          	bgeu	a5,a4,80007c26 <.L142>

80007c1c <.L141>:
            status = status_clk_div_invalid;
80007c1c:	6795                	lui	a5,0x5
80007c1e:	5f078793          	addi	a5,a5,1520 # 55f0 <__HEAPSIZE__+0x15f0>
80007c22:	ce3e                	sw	a5,28(sp)
        break;
80007c24:	a069                	j	80007cae <.L144>

80007c26 <.L142>:
            clock_source_t source = GET_CLOCK_SOURCE_FROM_CLK_SRC(src);
80007c26:	00b14783          	lbu	a5,11(sp)
80007c2a:	8bbd                	andi	a5,a5,15
80007c2c:	00f109a3          	sb	a5,19(sp)
            sysctl_config_clock(HPM_SYSCTL, (clock_node_t) node_or_instance, source, div);
80007c30:	47d2                	lw	a5,20(sp)
80007c32:	0ff7f793          	zext.b	a5,a5
80007c36:	01314703          	lbu	a4,19(sp)
80007c3a:	4692                	lw	a3,4(sp)
80007c3c:	863a                	mv	a2,a4
80007c3e:	85be                	mv	a1,a5
80007c40:	f4000537          	lui	a0,0xf4000
80007c44:	973fc0ef          	jal	800045b6 <sysctl_config_clock>

80007c48 <.LBE12>:
        break;
80007c48:	a09d                	j	80007cae <.L144>

80007c4a <.L130>:
        status = status_clk_operation_unsupported;
80007c4a:	6795                	lui	a5,0x5
80007c4c:	5f378793          	addi	a5,a5,1523 # 55f3 <__HEAPSIZE__+0x15f3>
80007c50:	ce3e                	sw	a5,28(sp)
        break;
80007c52:	a8b1                	j	80007cae <.L144>

80007c54 <.L134>:
        status = status_clk_fixed;
80007c54:	6795                	lui	a5,0x5
80007c56:	5fb78793          	addi	a5,a5,1531 # 55fb <__HEAPSIZE__+0x15fb>
80007c5a:	ce3e                	sw	a5,28(sp)
        break;
80007c5c:	a889                	j	80007cae <.L144>

80007c5e <.L139>:
        status = status_clk_shared_ahb;
80007c5e:	6795                	lui	a5,0x5
80007c60:	5f478793          	addi	a5,a5,1524 # 55f4 <__HEAPSIZE__+0x15f4>
80007c64:	ce3e                	sw	a5,28(sp)
        break;
80007c66:	a0a1                	j	80007cae <.L144>

80007c68 <.L138>:
        status = status_clk_shared_axif;
80007c68:	6795                	lui	a5,0x5
80007c6a:	5f578793          	addi	a5,a5,1525 # 55f5 <__HEAPSIZE__+0x15f5>
80007c6e:	ce3e                	sw	a5,28(sp)
        break;
80007c70:	a83d                	j	80007cae <.L144>

80007c72 <.L137>:
        status = status_clk_shared_axis;
80007c72:	6795                	lui	a5,0x5
80007c74:	5f678793          	addi	a5,a5,1526 # 55f6 <__HEAPSIZE__+0x15f6>
80007c78:	ce3e                	sw	a5,28(sp)
        break;
80007c7a:	a815                	j	80007cae <.L144>

80007c7c <.L136>:
        status = status_clk_shared_axic;
80007c7c:	6795                	lui	a5,0x5
80007c7e:	5f778793          	addi	a5,a5,1527 # 55f7 <__HEAPSIZE__+0x15f7>
80007c82:	ce3e                	sw	a5,28(sp)
        break;
80007c84:	a02d                	j	80007cae <.L144>

80007c86 <.L135>:
        status = status_clk_shared_axin;
80007c86:	6795                	lui	a5,0x5
80007c88:	5f878793          	addi	a5,a5,1528 # 55f8 <__HEAPSIZE__+0x15f8>
80007c8c:	ce3e                	sw	a5,28(sp)
        break;
80007c8e:	a005                	j	80007cae <.L144>

80007c90 <.L133>:
        status = status_clk_shared_cpu0;
80007c90:	6795                	lui	a5,0x5
80007c92:	5f978793          	addi	a5,a5,1529 # 55f9 <__HEAPSIZE__+0x15f9>
80007c96:	ce3e                	sw	a5,28(sp)
        break;
80007c98:	a819                	j	80007cae <.L144>

80007c9a <.L132>:
        status = status_clk_shared_cpu1;
80007c9a:	6795                	lui	a5,0x5
80007c9c:	5fa78793          	addi	a5,a5,1530 # 55fa <__HEAPSIZE__+0x15fa>
80007ca0:	ce3e                	sw	a5,28(sp)
        break;
80007ca2:	a031                	j	80007cae <.L144>

80007ca4 <.L129>:
        status = status_clk_src_invalid;
80007ca4:	6795                	lui	a5,0x5
80007ca6:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
80007caa:	ce3e                	sw	a5,28(sp)
        break;
80007cac:	0001                	nop

80007cae <.L144>:
    return status;
80007cae:	47f2                	lw	a5,28(sp)
}
80007cb0:	853e                	mv	a0,a5
80007cb2:	50b2                	lw	ra,44(sp)
80007cb4:	6145                	addi	sp,sp,48
80007cb6:	8082                	ret

Disassembly of section .text.clock_connect_group_to_cpu:

80007cb8 <clock_connect_group_to_cpu>:
{
80007cb8:	1141                	addi	sp,sp,-16
80007cba:	c62a                	sw	a0,12(sp)
80007cbc:	c42e                	sw	a1,8(sp)
    if (cpu < 2U) {
80007cbe:	4722                	lw	a4,8(sp)
80007cc0:	4785                	li	a5,1
80007cc2:	00e7ee63          	bltu	a5,a4,80007cde <.L164>
        HPM_SYSCTL->AFFILIATE[cpu].SET = (1UL << group);
80007cc6:	f40006b7          	lui	a3,0xf4000
80007cca:	47b2                	lw	a5,12(sp)
80007ccc:	4705                	li	a4,1
80007cce:	00f71733          	sll	a4,a4,a5
80007cd2:	47a2                	lw	a5,8(sp)
80007cd4:	09078793          	addi	a5,a5,144
80007cd8:	0792                	slli	a5,a5,0x4
80007cda:	97b6                	add	a5,a5,a3
80007cdc:	c3d8                	sw	a4,4(a5)

80007cde <.L164>:
}
80007cde:	0001                	nop
80007ce0:	0141                	addi	sp,sp,16
80007ce2:	8082                	ret

Disassembly of section .text.clock_get_core_clock_ticks_per_ms:

80007ce4 <clock_get_core_clock_ticks_per_ms>:
{
80007ce4:	1141                	addi	sp,sp,-16
80007ce6:	c606                	sw	ra,12(sp)
    if (hpm_core_clock == 0U) {
80007ce8:	012007b7          	lui	a5,0x1200
80007cec:	05c7a783          	lw	a5,92(a5) # 120005c <hpm_core_clock>
80007cf0:	e399                	bnez	a5,80007cf6 <.L172>
        clock_update_core_clock();
80007cf2:	cabfc0ef          	jal	8000499c <clock_update_core_clock>

80007cf6 <.L172>:
    return (hpm_core_clock + FREQ_1KHz - 1U) / FREQ_1KHz;
80007cf6:	012007b7          	lui	a5,0x1200
80007cfa:	05c7a783          	lw	a5,92(a5) # 120005c <hpm_core_clock>
80007cfe:	3e778713          	addi	a4,a5,999
80007d02:	106257b7          	lui	a5,0x10625
80007d06:	dd378793          	addi	a5,a5,-557 # 10624dd3 <_extram_size+0xe624dd3>
80007d0a:	02f737b3          	mulhu	a5,a4,a5
80007d0e:	8399                	srli	a5,a5,0x6
}
80007d10:	853e                	mv	a0,a5
80007d12:	40b2                	lw	ra,12(sp)
80007d14:	0141                	addi	sp,sp,16
80007d16:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate_all:

80007d18 <l1c_dc_invalidate_all>:
{
80007d18:	1141                	addi	sp,sp,-16
80007d1a:	47dd                	li	a5,23
80007d1c:	00f107a3          	sb	a5,15(sp)

80007d20 <.LBB68>:
    write_csr(CSR_MCCTLCOMMAND, cmd);
80007d20:	00f14783          	lbu	a5,15(sp)
80007d24:	7cc79073          	csrw	0x7cc,a5
}
80007d28:	0001                	nop

80007d2a <.LBE68>:
}
80007d2a:	0001                	nop
80007d2c:	0141                	addi	sp,sp,16
80007d2e:	8082                	ret

Disassembly of section .text.init_uart0_pins:

80007d30 <init_uart0_pins>:
#include "board.h"


void init_uart0_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
80007d30:	f40407b7          	lui	a5,0xf4040
80007d34:	4709                	li	a4,2
80007d36:	c398                	sw	a4,0(a5)

    HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
80007d38:	f40407b7          	lui	a5,0xf4040
80007d3c:	4709                	li	a4,2
80007d3e:	c798                	sw	a4,8(a5)
}
80007d40:	0001                	nop
80007d42:	8082                	ret

Disassembly of section .text.init_uart1_pins:

80007d44 <init_uart1_pins>:

void init_uart1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PY07].FUNC_CTL = IOC_PY07_FUNC_CTL_UART1_TXD;
80007d44:	f4040737          	lui	a4,0xf4040
80007d48:	6785                	lui	a5,0x1
80007d4a:	97ba                	add	a5,a5,a4
80007d4c:	4709                	li	a4,2
80007d4e:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>
    HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL = PIOC_PY07_FUNC_CTL_SOC_PY_07;
80007d52:	f4118737          	lui	a4,0xf4118
80007d56:	6785                	lui	a5,0x1
80007d58:	97ba                	add	a5,a5,a4
80007d5a:	470d                	li	a4,3
80007d5c:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>

    HPM_IOC->PAD[IOC_PAD_PY06].FUNC_CTL = IOC_PY06_FUNC_CTL_UART1_RXD;
80007d60:	f4040737          	lui	a4,0xf4040
80007d64:	6785                	lui	a5,0x1
80007d66:	97ba                	add	a5,a5,a4
80007d68:	4709                	li	a4,2
80007d6a:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
    HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL = PIOC_PY06_FUNC_CTL_SOC_PY_06;
80007d6e:	f4118737          	lui	a4,0xf4118
80007d72:	6785                	lui	a5,0x1
80007d74:	97ba                	add	a5,a5,a4
80007d76:	470d                	li	a4,3
80007d78:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
}
80007d7c:	0001                	nop
80007d7e:	8082                	ret

Disassembly of section .text.init_uart14_pins:

80007d80 <init_uart14_pins>:

void init_uart14_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PF24].FUNC_CTL = IOC_PF24_FUNC_CTL_UART14_TXD;
80007d80:	f40407b7          	lui	a5,0xf4040
80007d84:	4709                	li	a4,2
80007d86:	5ce7a023          	sw	a4,1472(a5) # f40405c0 <__AHB_SRAM_segment_end__+0x3e385c0>

    HPM_IOC->PAD[IOC_PAD_PF25].FUNC_CTL = IOC_PF25_FUNC_CTL_UART14_RXD;
80007d8a:	f40407b7          	lui	a5,0xf4040
80007d8e:	4709                	li	a4,2
80007d90:	5ce7a423          	sw	a4,1480(a5) # f40405c8 <__AHB_SRAM_segment_end__+0x3e385c8>
}
80007d94:	0001                	nop
80007d96:	8082                	ret

Disassembly of section .text.init_puart_pins:

80007d98 <init_puart_pins>:

void init_puart_pins(void)
{
    HPM_PIOC->PAD[IOC_PAD_PY00].FUNC_CTL = PIOC_PY00_FUNC_CTL_PURT_TXD;
80007d98:	f4118737          	lui	a4,0xf4118
80007d9c:	6785                	lui	a5,0x1
80007d9e:	97ba                	add	a5,a5,a4
80007da0:	4705                	li	a4,1
80007da2:	e0e7a023          	sw	a4,-512(a5) # e00 <__NOR_CFG_OPTION_segment_size__+0x200>

    HPM_PIOC->PAD[IOC_PAD_PY01].FUNC_CTL = PIOC_PY01_FUNC_CTL_PURT_RXD;
80007da6:	f4118737          	lui	a4,0xf4118
80007daa:	6785                	lui	a5,0x1
80007dac:	97ba                	add	a5,a5,a4
80007dae:	4705                	li	a4,1
80007db0:	e0e7a423          	sw	a4,-504(a5) # e08 <__NOR_CFG_OPTION_segment_size__+0x208>
}
80007db4:	0001                	nop
80007db6:	8082                	ret

Disassembly of section .text.init_pwm1_pins:

80007db8 <init_pwm1_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_TRGM_P_05;
}

void init_pwm1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PE08].FUNC_CTL = IOC_PE08_FUNC_CTL_PWM1_P_0;
80007db8:	f40407b7          	lui	a5,0xf4040
80007dbc:	4741                	li	a4,16
80007dbe:	44e7a023          	sw	a4,1088(a5) # f4040440 <__AHB_SRAM_segment_end__+0x3e38440>

    HPM_IOC->PAD[IOC_PAD_PE09].FUNC_CTL = IOC_PE09_FUNC_CTL_PWM1_P_1;
80007dc2:	f40407b7          	lui	a5,0xf4040
80007dc6:	4741                	li	a4,16
80007dc8:	44e7a423          	sw	a4,1096(a5) # f4040448 <__AHB_SRAM_segment_end__+0x3e38448>

    HPM_IOC->PAD[IOC_PAD_PE10].FUNC_CTL = IOC_PE10_FUNC_CTL_PWM1_P_2;
80007dcc:	f40407b7          	lui	a5,0xf4040
80007dd0:	4741                	li	a4,16
80007dd2:	44e7a823          	sw	a4,1104(a5) # f4040450 <__AHB_SRAM_segment_end__+0x3e38450>

    HPM_IOC->PAD[IOC_PAD_PE11].FUNC_CTL = IOC_PE11_FUNC_CTL_PWM1_P_3;
80007dd6:	f40407b7          	lui	a5,0xf4040
80007dda:	4741                	li	a4,16
80007ddc:	44e7ac23          	sw	a4,1112(a5) # f4040458 <__AHB_SRAM_segment_end__+0x3e38458>

    HPM_IOC->PAD[IOC_PAD_PE12].FUNC_CTL = IOC_PE12_FUNC_CTL_PWM1_P_4;
80007de0:	f40407b7          	lui	a5,0xf4040
80007de4:	4741                	li	a4,16
80007de6:	46e7a023          	sw	a4,1120(a5) # f4040460 <__AHB_SRAM_segment_end__+0x3e38460>

    HPM_IOC->PAD[IOC_PAD_PE13].FUNC_CTL = IOC_PE13_FUNC_CTL_PWM1_P_5;
80007dea:	f40407b7          	lui	a5,0xf4040
80007dee:	4741                	li	a4,16
80007df0:	46e7a423          	sw	a4,1128(a5) # f4040468 <__AHB_SRAM_segment_end__+0x3e38468>
}
80007df4:	0001                	nop
80007df6:	8082                	ret

Disassembly of section .text.init_qeiv2_qei0_ab_pins:

80007df8 <init_qeiv2_qei0_ab_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_QEI0_Z;
}

void init_qeiv2_qei0_ab_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PB07].FUNC_CTL = IOC_PB07_FUNC_CTL_QEI0_A;
80007df8:	f40407b7          	lui	a5,0xf4040
80007dfc:	4751                	li	a4,20
80007dfe:	12e7ac23          	sw	a4,312(a5) # f4040138 <__AHB_SRAM_segment_end__+0x3e38138>

    HPM_IOC->PAD[IOC_PAD_PB06].FUNC_CTL = IOC_PB06_FUNC_CTL_QEI0_B;
80007e02:	f40407b7          	lui	a5,0xf4040
80007e06:	4751                	li	a4,20
80007e08:	12e7a823          	sw	a4,304(a5) # f4040130 <__AHB_SRAM_segment_end__+0x3e38130>
}
80007e0c:	0001                	nop
80007e0e:	8082                	ret

Disassembly of section .text.init_adc_bldc_pins:

80007e10 <init_adc_bldc_pins>:
}

void init_adc_bldc_pins(void)
{
    /* ADC_IU: ADC0.14 / ADC1.14 */
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e10:	f40407b7          	lui	a5,0xf4040
80007e14:	10000713          	li	a4,256
80007e18:	52e7a823          	sw	a4,1328(a5) # f4040530 <__AHB_SRAM_segment_end__+0x3e38530>

    /* ADC_IV: ADC0.10 / ADC1.10 */
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e1c:	f40407b7          	lui	a5,0xf4040
80007e20:	10000713          	li	a4,256
80007e24:	54e7a023          	sw	a4,1344(a5) # f4040540 <__AHB_SRAM_segment_end__+0x3e38540>

    /* ADC_IW: ADC2.11 / ADC3.11 */
    HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e28:	f40407b7          	lui	a5,0xf4040
80007e2c:	10000713          	li	a4,256
80007e30:	58e7ac23          	sw	a4,1432(a5) # f4040598 <__AHB_SRAM_segment_end__+0x3e38598>

    /* ADC_A: ADC0.1 / ADC1.1 */
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e34:	f40407b7          	lui	a5,0xf4040
80007e38:	10000713          	li	a4,256
80007e3c:	54e7a823          	sw	a4,1360(a5) # f4040550 <__AHB_SRAM_segment_end__+0x3e38550>

    /* ADC_B: ADC0.15 / ADC1.15 */
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e40:	f40407b7          	lui	a5,0xf4040
80007e44:	10000713          	li	a4,256
80007e48:	52e7ac23          	sw	a4,1336(a5) # f4040538 <__AHB_SRAM_segment_end__+0x3e38538>

    /* ADC_C: ADC2.00 / ADC3.00 */
    HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e4c:	f40407b7          	lui	a5,0xf4040
80007e50:	10000713          	li	a4,256
80007e54:	5ce7ac23          	sw	a4,1496(a5) # f40405d8 <__AHB_SRAM_segment_end__+0x3e385d8>

    /* ADC_D: ADC2.03 / ADC3.03 */
    HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007e58:	f40407b7          	lui	a5,0xf4040
80007e5c:	10000713          	li	a4,256
80007e60:	5ae7a023          	sw	a4,1440(a5) # f40405a0 <__AHB_SRAM_segment_end__+0x3e385a0>
}
80007e64:	0001                	nop
80007e66:	8082                	ret

Disassembly of section .text.gptmr_check_status:

80007e68 <gptmr_check_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline bool gptmr_check_status(GPTMR_Type *ptr, uint32_t mask)
{
80007e68:	1141                	addi	sp,sp,-16
80007e6a:	c62a                	sw	a0,12(sp)
80007e6c:	c42e                	sw	a1,8(sp)
    return (ptr->SR & mask) == mask;
80007e6e:	47b2                	lw	a5,12(sp)
80007e70:	2007a703          	lw	a4,512(a5)
80007e74:	47a2                	lw	a5,8(sp)
80007e76:	8ff9                	and	a5,a5,a4
80007e78:	4722                	lw	a4,8(sp)
80007e7a:	40f707b3          	sub	a5,a4,a5
80007e7e:	0017b793          	seqz	a5,a5
80007e82:	0ff7f793          	zext.b	a5,a5
}
80007e86:	853e                	mv	a0,a5
80007e88:	0141                	addi	sp,sp,16
80007e8a:	8082                	ret

Disassembly of section .text.gptmr_clear_status:

80007e8c <gptmr_clear_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline void gptmr_clear_status(GPTMR_Type *ptr, uint32_t mask)
{
80007e8c:	1141                	addi	sp,sp,-16
80007e8e:	c62a                	sw	a0,12(sp)
80007e90:	c42e                	sw	a1,8(sp)
    ptr->SR = mask;
80007e92:	47b2                	lw	a5,12(sp)
80007e94:	4722                	lw	a4,8(sp)
80007e96:	20e7a023          	sw	a4,512(a5)
}
80007e9a:	0001                	nop
80007e9c:	0141                	addi	sp,sp,16
80007e9e:	8082                	ret

Disassembly of section .text.board_init_console:

80007ea0 <board_init_console>:
{
80007ea0:	1101                	addi	sp,sp,-32
80007ea2:	ce06                	sw	ra,28(sp)
    init_uart_pins((UART_Type *) BOARD_CONSOLE_UART_BASE);
80007ea4:	f0040537          	lui	a0,0xf0040
80007ea8:	2ee5                	jal	800082a0 <init_uart_pins>
    clock_add_to_group(BOARD_CONSOLE_UART_CLK_NAME, 0);
80007eaa:	4581                	li	a1,0
80007eac:	012107b7          	lui	a5,0x1210
80007eb0:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xff75>
80007eb4:	a1dfc0ef          	jal	800048d0 <clock_add_to_group>
    cfg.type = BOARD_CONSOLE_TYPE;
80007eb8:	c002                	sw	zero,0(sp)
    cfg.base = (uint32_t) BOARD_CONSOLE_UART_BASE;
80007eba:	f00407b7          	lui	a5,0xf0040
80007ebe:	c23e                	sw	a5,4(sp)
    cfg.src_freq_in_hz = clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME);
80007ec0:	012107b7          	lui	a5,0x1210
80007ec4:	02178513          	addi	a0,a5,33 # 1210021 <__AXI_SRAM_segment_used_end__+0xff75>
80007ec8:	36b9                	jal	80007a16 <clock_get_frequency>
80007eca:	87aa                	mv	a5,a0
80007ecc:	c43e                	sw	a5,8(sp)
    cfg.baudrate = BOARD_CONSOLE_UART_BAUDRATE;
80007ece:	67f1                	lui	a5,0x1c
80007ed0:	20078793          	addi	a5,a5,512 # 1c200 <__FLASH_segment_used_size__+0x141f8>
80007ed4:	c63e                	sw	a5,12(sp)
    if (status_success != console_init(&cfg)) {
80007ed6:	878a                	mv	a5,sp
80007ed8:	853e                	mv	a0,a5
80007eda:	720010ef          	jal	800095fa <console_init>
80007ede:	87aa                	mv	a5,a0
80007ee0:	c391                	beqz	a5,80007ee4 <.L48>

80007ee2 <.L47>:
        while (1) {
80007ee2:	a001                	j	80007ee2 <.L47>

80007ee4 <.L48>:
}
80007ee4:	0001                	nop
80007ee6:	40f2                	lw	ra,28(sp)
80007ee8:	6105                	addi	sp,sp,32
80007eea:	8082                	ret

Disassembly of section .text.board_print_clock_freq:

80007eec <board_print_clock_freq>:
{
80007eec:	1141                	addi	sp,sp,-16
80007eee:	c606                	sw	ra,12(sp)
    printf("==============================\n");
80007ef0:	d7018513          	addi	a0,gp,-656 # 80003608 <.LC0>
80007ef4:	b24fe0ef          	jal	80006218 <printf>
    printf(" %s clock summary\n", BOARD_NAME);
80007ef8:	d9018593          	addi	a1,gp,-624 # 80003628 <.LC1>
80007efc:	d9c18513          	addi	a0,gp,-612 # 80003634 <.LC2>
80007f00:	b18fe0ef          	jal	80006218 <printf>
    printf("==============================\n");
80007f04:	d7018513          	addi	a0,gp,-656 # 80003608 <.LC0>
80007f08:	b10fe0ef          	jal	80006218 <printf>
    printf("cpu0:\t\t %dHz\n", clock_get_frequency(clock_cpu0));
80007f0c:	4501                	li	a0,0
80007f0e:	3621                	jal	80007a16 <clock_get_frequency>
80007f10:	87aa                	mv	a5,a0
80007f12:	85be                	mv	a1,a5
80007f14:	db018513          	addi	a0,gp,-592 # 80003648 <.LC3>
80007f18:	b00fe0ef          	jal	80006218 <printf>
    printf("cpu1:\t\t %dHz\n", clock_get_frequency(clock_cpu1));
80007f1c:	000807b7          	lui	a5,0x80
80007f20:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80007f24:	3ccd                	jal	80007a16 <clock_get_frequency>
80007f26:	87aa                	mv	a5,a0
80007f28:	85be                	mv	a1,a5
80007f2a:	dc018513          	addi	a0,gp,-576 # 80003658 <.LC4>
80007f2e:	aeafe0ef          	jal	80006218 <printf>
    printf("ahb:\t\t %luHz\n", clock_get_frequency(clock_ahb0));
80007f32:	010007b7          	lui	a5,0x1000
80007f36:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80007f3a:	3cf1                	jal	80007a16 <clock_get_frequency>
80007f3c:	87aa                	mv	a5,a0
80007f3e:	85be                	mv	a1,a5
80007f40:	dd018513          	addi	a0,gp,-560 # 80003668 <.LC5>
80007f44:	ad4fe0ef          	jal	80006218 <printf>
    printf("axif:\t\t %dHz\n", clock_get_frequency(clock_axif));
80007f48:	77c1                	lui	a5,0xffff0
80007f4a:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80007f4e:	34e1                	jal	80007a16 <clock_get_frequency>
80007f50:	87aa                	mv	a5,a0
80007f52:	85be                	mv	a1,a5
80007f54:	de018513          	addi	a0,gp,-544 # 80003678 <.LC6>
80007f58:	ac0fe0ef          	jal	80006218 <printf>
    printf("axis:\t\t %dHz\n", clock_get_frequency(clock_axis));
80007f5c:	010107b7          	lui	a5,0x1010
80007f60:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80007f64:	3c4d                	jal	80007a16 <clock_get_frequency>
80007f66:	87aa                	mv	a5,a0
80007f68:	85be                	mv	a1,a5
80007f6a:	df018513          	addi	a0,gp,-528 # 80003688 <.LC7>
80007f6e:	aaafe0ef          	jal	80006218 <printf>
    printf("axic:\t\t %dHz\n", clock_get_frequency(clock_axic));
80007f72:	010207b7          	lui	a5,0x1020
80007f76:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
80007f7a:	3c71                	jal	80007a16 <clock_get_frequency>
80007f7c:	87aa                	mv	a5,a0
80007f7e:	85be                	mv	a1,a5
80007f80:	e0018513          	addi	a0,gp,-512 # 80003698 <.LC8>
80007f84:	a94fe0ef          	jal	80006218 <printf>
    printf("axin:\t\t %dHz\n", clock_get_frequency(clock_axin));
80007f88:	010307b7          	lui	a5,0x1030
80007f8c:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
80007f90:	3459                	jal	80007a16 <clock_get_frequency>
80007f92:	87aa                	mv	a5,a0
80007f94:	85be                	mv	a1,a5
80007f96:	e1018513          	addi	a0,gp,-496 # 800036a8 <.LC9>
80007f9a:	a7efe0ef          	jal	80006218 <printf>
    printf("xpi0:\t\t %dHz\n", clock_get_frequency(clock_xpi0));
80007f9e:	016f07b7          	lui	a5,0x16f0
80007fa2:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
80007fa6:	3c85                	jal	80007a16 <clock_get_frequency>
80007fa8:	87aa                	mv	a5,a0
80007faa:	85be                	mv	a1,a5
80007fac:	e2018513          	addi	a0,gp,-480 # 800036b8 <.LC10>
80007fb0:	a68fe0ef          	jal	80006218 <printf>
    printf("femc:\t\t %luHz\n", clock_get_frequency(clock_femc));
80007fb4:	017007b7          	lui	a5,0x1700
80007fb8:	04078513          	addi	a0,a5,64 # 1700040 <__SHARE_RAM_segment_end__+0x400040>
80007fbc:	3ca9                	jal	80007a16 <clock_get_frequency>
80007fbe:	87aa                	mv	a5,a0
80007fc0:	85be                	mv	a1,a5
80007fc2:	e3018513          	addi	a0,gp,-464 # 800036c8 <.LC11>
80007fc6:	a52fe0ef          	jal	80006218 <printf>
    printf("mchtmr0:\t %dHz\n", clock_get_frequency(clock_mchtmr0));
80007fca:	010607b7          	lui	a5,0x1060
80007fce:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80007fd2:	3491                	jal	80007a16 <clock_get_frequency>
80007fd4:	87aa                	mv	a5,a0
80007fd6:	85be                	mv	a1,a5
80007fd8:	e4018513          	addi	a0,gp,-448 # 800036d8 <.LC12>
80007fdc:	a3cfe0ef          	jal	80006218 <printf>
    printf("mchtmr1:\t %dHz\n", clock_get_frequency(clock_mchtmr1));
80007fe0:	010807b7          	lui	a5,0x1080
80007fe4:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80007fe8:	343d                	jal	80007a16 <clock_get_frequency>
80007fea:	87aa                	mv	a5,a0
80007fec:	85be                	mv	a1,a5
80007fee:	e5018513          	addi	a0,gp,-432 # 800036e8 <.LC13>
80007ff2:	a26fe0ef          	jal	80006218 <printf>
    printf("==============================\n");
80007ff6:	d7018513          	addi	a0,gp,-656 # 80003608 <.LC0>
80007ffa:	a1efe0ef          	jal	80006218 <printf>
}
80007ffe:	0001                	nop
80008000:	40b2                	lw	ra,12(sp)
80008002:	0141                	addi	sp,sp,16
80008004:	8082                	ret

Disassembly of section .text.board_turnoff_rgb_led:

80008006 <board_turnoff_rgb_led>:
{
80008006:	1141                	addi	sp,sp,-16
    uint32_t pad_ctl = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(BOARD_LED_OFF_LEVEL);
80008008:	000207b7          	lui	a5,0x20
8000800c:	c63e                	sw	a5,12(sp)
    HPM_IOC->PAD[IOC_PAD_PE14].FUNC_CTL = IOC_PE14_FUNC_CTL_GPIO_E_14;
8000800e:	f40407b7          	lui	a5,0xf4040
80008012:	4607a823          	sw	zero,1136(a5) # f4040470 <__AHB_SRAM_segment_end__+0x3e38470>
    HPM_IOC->PAD[IOC_PAD_PE15].FUNC_CTL = IOC_PE15_FUNC_CTL_GPIO_E_15;
80008016:	f40407b7          	lui	a5,0xf4040
8000801a:	4607ac23          	sw	zero,1144(a5) # f4040478 <__AHB_SRAM_segment_end__+0x3e38478>
    HPM_IOC->PAD[IOC_PAD_PE04].FUNC_CTL = IOC_PE04_FUNC_CTL_GPIO_E_04;
8000801e:	f40407b7          	lui	a5,0xf4040
80008022:	4207a023          	sw	zero,1056(a5) # f4040420 <__AHB_SRAM_segment_end__+0x3e38420>
    HPM_IOC->PAD[IOC_PAD_PE14].PAD_CTL = pad_ctl;
80008026:	f40407b7          	lui	a5,0xf4040
8000802a:	4732                	lw	a4,12(sp)
8000802c:	46e7aa23          	sw	a4,1140(a5) # f4040474 <__AHB_SRAM_segment_end__+0x3e38474>
    HPM_IOC->PAD[IOC_PAD_PE15].PAD_CTL = pad_ctl;
80008030:	f40407b7          	lui	a5,0xf4040
80008034:	4732                	lw	a4,12(sp)
80008036:	46e7ae23          	sw	a4,1148(a5) # f404047c <__AHB_SRAM_segment_end__+0x3e3847c>
    HPM_IOC->PAD[IOC_PAD_PE04].PAD_CTL = pad_ctl;
8000803a:	f40407b7          	lui	a5,0xf4040
8000803e:	4732                	lw	a4,12(sp)
80008040:	42e7a223          	sw	a4,1060(a5) # f4040424 <__AHB_SRAM_segment_end__+0x3e38424>
}
80008044:	0001                	nop
80008046:	0141                	addi	sp,sp,16
80008048:	8082                	ret

Disassembly of section .text.board_init:

8000804a <board_init>:
{
8000804a:	1141                	addi	sp,sp,-16
8000804c:	c606                	sw	ra,12(sp)
    board_turnoff_rgb_led();
8000804e:	3f65                	jal	80008006 <board_turnoff_rgb_led>
    board_init_clock();
80008050:	b13fc0ef          	jal	80004b62 <board_init_clock>
    board_init_console();
80008054:	35b1                	jal	80007ea0 <board_init_console>
    board_init_pmp();
80008056:	2015                	jal	8000807a <board_init_pmp>
    board_print_clock_freq();
80008058:	3d51                	jal	80007eec <board_print_clock_freq>
    board_print_banner();
8000805a:	ad3fc0ef          	jal	80004b2c <board_print_banner>
}
8000805e:	0001                	nop
80008060:	40b2                	lw	ra,12(sp)
80008062:	0141                	addi	sp,sp,16
80008064:	8082                	ret

Disassembly of section .text.board_delay_ms:

80008066 <board_delay_ms>:
{
80008066:	1101                	addi	sp,sp,-32
80008068:	ce06                	sw	ra,28(sp)
8000806a:	c62a                	sw	a0,12(sp)
    clock_cpu_delay_ms(ms);
8000806c:	4532                	lw	a0,12(sp)
8000806e:	89dfc0ef          	jal	8000490a <clock_cpu_delay_ms>
}
80008072:	0001                	nop
80008074:	40f2                	lw	ra,28(sp)
80008076:	6105                	addi	sp,sp,32
80008078:	8082                	ret

Disassembly of section .text.board_init_pmp:

8000807a <board_init_pmp>:
{
8000807a:	712d                	addi	sp,sp,-288
8000807c:	10112e23          	sw	ra,284(sp)
    pmp_entry_t pmp_entry[16] = {0};
80008080:	878a                	mv	a5,sp
80008082:	10000713          	li	a4,256
80008086:	863a                	mv	a2,a4
80008088:	4581                	li	a1,0
8000808a:	853e                	mv	a0,a5
8000808c:	2ba020ef          	jal	8000a346 <memset>
    uint8_t index = 0;
80008090:	100107a3          	sb	zero,271(sp)
    pmp_entry[index].pmp_addr = 0xFFFFFFFF;
80008094:	10f14783          	lbu	a5,271(sp)
80008098:	0792                	slli	a5,a5,0x4
8000809a:	11078793          	addi	a5,a5,272
8000809e:	978a                	add	a5,a5,sp
800080a0:	577d                	li	a4,-1
800080a2:	eee7aa23          	sw	a4,-268(a5)
    pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
800080a6:	10f14783          	lbu	a5,271(sp)
800080aa:	0792                	slli	a5,a5,0x4
800080ac:	11078793          	addi	a5,a5,272
800080b0:	978a                	add	a5,a5,sp
800080b2:	477d                	li	a4,31
800080b4:	eee78823          	sb	a4,-272(a5)
    index++;
800080b8:	10f14783          	lbu	a5,271(sp)
800080bc:	0785                	addi	a5,a5,1
800080be:	10f107a3          	sb	a5,271(sp)
    start_addr = (uint32_t) __noncacheable_start__;
800080c2:	012807b7          	lui	a5,0x1280
800080c6:	00078793          	mv	a5,a5
800080ca:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t) __noncacheable_end__;
800080ce:	012c07b7          	lui	a5,0x12c0
800080d2:	00078793          	mv	a5,a5
800080d6:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
800080da:	10412703          	lw	a4,260(sp)
800080de:	10812783          	lw	a5,264(sp)
800080e2:	40f707b3          	sub	a5,a4,a5
800080e6:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
800080ea:	10012783          	lw	a5,256(sp)
800080ee:	cfc5                	beqz	a5,800081a6 <.L127>
        assert((length & (length - 1U)) == 0U);
800080f0:	10012783          	lw	a5,256(sp)
800080f4:	fff78713          	addi	a4,a5,-1 # 12bffff <__AXI_SRAM_segment_end__+0x3ffff>
800080f8:	10012783          	lw	a5,256(sp)
800080fc:	8ff9                	and	a5,a5,a4
800080fe:	cb89                	beqz	a5,80008110 <.L128>
80008100:	20500613          	li	a2,517
80008104:	17018593          	addi	a1,gp,368 # 80003a08 <.LC21>
80008108:	1ac18513          	addi	a0,gp,428 # 80003a44 <.LC22>
8000810c:	a23fd0ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

80008110 <.L128>:
        assert((start_addr & (length - 1U)) == 0U);
80008110:	10012783          	lw	a5,256(sp)
80008114:	fff78713          	addi	a4,a5,-1
80008118:	10812783          	lw	a5,264(sp)
8000811c:	8ff9                	and	a5,a5,a4
8000811e:	cb89                	beqz	a5,80008130 <.L129>
80008120:	20600613          	li	a2,518
80008124:	17018593          	addi	a1,gp,368 # 80003a08 <.LC21>
80008128:	1cc18513          	addi	a0,gp,460 # 80003a64 <.LC23>
8000812c:	a03fd0ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

80008130 <.L129>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80008130:	10012783          	lw	a5,256(sp)
80008134:	0017d713          	srli	a4,a5,0x1
80008138:	10812783          	lw	a5,264(sp)
8000813c:	97ba                	add	a5,a5,a4
8000813e:	fff78713          	addi	a4,a5,-1
80008142:	10f14783          	lbu	a5,271(sp)
80008146:	8309                	srli	a4,a4,0x2
80008148:	0792                	slli	a5,a5,0x4
8000814a:	11078793          	addi	a5,a5,272
8000814e:	978a                	add	a5,a5,sp
80008150:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80008154:	10f14783          	lbu	a5,271(sp)
80008158:	0792                	slli	a5,a5,0x4
8000815a:	11078793          	addi	a5,a5,272
8000815e:	978a                	add	a5,a5,sp
80008160:	477d                	li	a4,31
80008162:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
80008166:	10012783          	lw	a5,256(sp)
8000816a:	0017d713          	srli	a4,a5,0x1
8000816e:	10812783          	lw	a5,264(sp)
80008172:	97ba                	add	a5,a5,a4
80008174:	fff78713          	addi	a4,a5,-1
80008178:	10f14783          	lbu	a5,271(sp)
8000817c:	8309                	srli	a4,a4,0x2
8000817e:	0792                	slli	a5,a5,0x4
80008180:	11078793          	addi	a5,a5,272
80008184:	978a                	add	a5,a5,sp
80008186:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
8000818a:	10f14783          	lbu	a5,271(sp)
8000818e:	0792                	slli	a5,a5,0x4
80008190:	11078793          	addi	a5,a5,272
80008194:	978a                	add	a5,a5,sp
80008196:	473d                	li	a4,15
80008198:	eee78c23          	sb	a4,-264(a5)
        index++;
8000819c:	10f14783          	lbu	a5,271(sp)
800081a0:	0785                	addi	a5,a5,1
800081a2:	10f107a3          	sb	a5,271(sp)

800081a6 <.L127>:
    start_addr = (uint32_t)__share_mem_start__;
800081a6:	012fc7b7          	lui	a5,0x12fc
800081aa:	00078793          	mv	a5,a5
800081ae:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t)__share_mem_end__;
800081b2:	013007b7          	lui	a5,0x1300
800081b6:	00078793          	mv	a5,a5
800081ba:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
800081be:	10412703          	lw	a4,260(sp)
800081c2:	10812783          	lw	a5,264(sp)
800081c6:	40f707b3          	sub	a5,a4,a5
800081ca:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
800081ce:	10012783          	lw	a5,256(sp)
800081d2:	cfc5                	beqz	a5,8000828a <.L130>
        assert((length & (length - 1U)) == 0U);
800081d4:	10012783          	lw	a5,256(sp)
800081d8:	fff78713          	addi	a4,a5,-1 # 12fffff <__SHARE_RAM_segment_start__+0x3fff>
800081dc:	10012783          	lw	a5,256(sp)
800081e0:	8ff9                	and	a5,a5,a4
800081e2:	cb89                	beqz	a5,800081f4 <.L131>
800081e4:	21600613          	li	a2,534
800081e8:	17018593          	addi	a1,gp,368 # 80003a08 <.LC21>
800081ec:	1ac18513          	addi	a0,gp,428 # 80003a44 <.LC22>
800081f0:	93ffd0ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

800081f4 <.L131>:
        assert((start_addr & (length - 1U)) == 0U);
800081f4:	10012783          	lw	a5,256(sp)
800081f8:	fff78713          	addi	a4,a5,-1
800081fc:	10812783          	lw	a5,264(sp)
80008200:	8ff9                	and	a5,a5,a4
80008202:	cb89                	beqz	a5,80008214 <.L132>
80008204:	21700613          	li	a2,535
80008208:	17018593          	addi	a1,gp,368 # 80003a08 <.LC21>
8000820c:	1cc18513          	addi	a0,gp,460 # 80003a64 <.LC23>
80008210:	91ffd0ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

80008214 <.L132>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80008214:	10012783          	lw	a5,256(sp)
80008218:	0017d713          	srli	a4,a5,0x1
8000821c:	10812783          	lw	a5,264(sp)
80008220:	97ba                	add	a5,a5,a4
80008222:	fff78713          	addi	a4,a5,-1
80008226:	10f14783          	lbu	a5,271(sp)
8000822a:	8309                	srli	a4,a4,0x2
8000822c:	0792                	slli	a5,a5,0x4
8000822e:	11078793          	addi	a5,a5,272
80008232:	978a                	add	a5,a5,sp
80008234:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80008238:	10f14783          	lbu	a5,271(sp)
8000823c:	0792                	slli	a5,a5,0x4
8000823e:	11078793          	addi	a5,a5,272
80008242:	978a                	add	a5,a5,sp
80008244:	477d                	li	a4,31
80008246:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
8000824a:	10012783          	lw	a5,256(sp)
8000824e:	0017d713          	srli	a4,a5,0x1
80008252:	10812783          	lw	a5,264(sp)
80008256:	97ba                	add	a5,a5,a4
80008258:	fff78713          	addi	a4,a5,-1
8000825c:	10f14783          	lbu	a5,271(sp)
80008260:	8309                	srli	a4,a4,0x2
80008262:	0792                	slli	a5,a5,0x4
80008264:	11078793          	addi	a5,a5,272
80008268:	978a                	add	a5,a5,sp
8000826a:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
8000826e:	10f14783          	lbu	a5,271(sp)
80008272:	0792                	slli	a5,a5,0x4
80008274:	11078793          	addi	a5,a5,272
80008278:	978a                	add	a5,a5,sp
8000827a:	473d                	li	a4,15
8000827c:	eee78c23          	sb	a4,-264(a5)
        index++;
80008280:	10f14783          	lbu	a5,271(sp)
80008284:	0785                	addi	a5,a5,1
80008286:	10f107a3          	sb	a5,271(sp)

8000828a <.L130>:
    pmp_config(&pmp_entry[0], index);
8000828a:	10f14703          	lbu	a4,271(sp)
8000828e:	878a                	mv	a5,sp
80008290:	85ba                	mv	a1,a4
80008292:	853e                	mv	a0,a5
80008294:	2b89                	jal	800087e6 <pmp_config>
}
80008296:	0001                	nop
80008298:	11c12083          	lw	ra,284(sp)
8000829c:	6115                	addi	sp,sp,288
8000829e:	8082                	ret

Disassembly of section .text.init_uart_pins:

800082a0 <init_uart_pins>:
    }
}
#endif

void init_uart_pins(UART_Type *ptr)
{
800082a0:	1101                	addi	sp,sp,-32
800082a2:	ce06                	sw	ra,28(sp)
800082a4:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_UART0) {
800082a6:	4732                	lw	a4,12(sp)
800082a8:	f00407b7          	lui	a5,0xf0040
800082ac:	00f71463          	bne	a4,a5,800082b4 <.L252>
        init_uart0_pins();
800082b0:	3441                	jal	80007d30 <init_uart0_pins>
    } else if (ptr == HPM_PUART) {
        init_puart_pins();
    } else {
        ;
    }
}
800082b2:	a02d                	j	800082dc <.L256>

800082b4 <.L252>:
    } else if (ptr == HPM_UART1) {
800082b4:	4732                	lw	a4,12(sp)
800082b6:	f00447b7          	lui	a5,0xf0044
800082ba:	00f71463          	bne	a4,a5,800082c2 <.L254>
        init_uart1_pins();
800082be:	3459                	jal	80007d44 <init_uart1_pins>
}
800082c0:	a831                	j	800082dc <.L256>

800082c2 <.L254>:
    } else if (ptr == HPM_UART14) {
800082c2:	4732                	lw	a4,12(sp)
800082c4:	f01987b7          	lui	a5,0xf0198
800082c8:	00f71463          	bne	a4,a5,800082d0 <.L255>
        init_uart14_pins();
800082cc:	3c55                	jal	80007d80 <init_uart14_pins>
}
800082ce:	a039                	j	800082dc <.L256>

800082d0 <.L255>:
    } else if (ptr == HPM_PUART) {
800082d0:	4732                	lw	a4,12(sp)
800082d2:	f41247b7          	lui	a5,0xf4124
800082d6:	00f71363          	bne	a4,a5,800082dc <.L256>
        init_puart_pins();
800082da:	3c7d                	jal	80007d98 <init_puart_pins>

800082dc <.L256>:
}
800082dc:	0001                	nop
800082de:	40f2                	lw	ra,28(sp)
800082e0:	6105                	addi	sp,sp,32
800082e2:	8082                	ret

Disassembly of section .text.init_qei_trgm_pins:

800082e4 <init_qei_trgm_pins>:
{
    init_qeiv2_uvw_pins(BOARD_BLDC_QEIV2_BASE);
}

void init_qei_trgm_pins(void)
{
800082e4:	1141                	addi	sp,sp,-16
800082e6:	c606                	sw	ra,12(sp)
    init_qeiv2_ab_pins(BOARD_BLDC_QEIV2_BASE);
800082e8:	f0400537          	lui	a0,0xf0400
800082ec:	2015                	jal	80008310 <init_qeiv2_ab_pins>
}
800082ee:	0001                	nop
800082f0:	40b2                	lw	ra,12(sp)
800082f2:	0141                	addi	sp,sp,16
800082f4:	8082                	ret

Disassembly of section .text.init_pwm_pins:

800082f6 <init_pwm_pins>:

void init_pwm_pins(PWMV2_Type *ptr)
{
800082f6:	1101                	addi	sp,sp,-32
800082f8:	ce06                	sw	ra,28(sp)
800082fa:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_PWM1) {
800082fc:	4732                	lw	a4,12(sp)
800082fe:	f04247b7          	lui	a5,0xf0424
80008302:	00f71363          	bne	a4,a5,80008308 <.L278>
        init_pwm1_pins();
80008306:	3c4d                	jal	80007db8 <init_pwm1_pins>

80008308 <.L278>:
    } else {
        ;
    }
}
80008308:	0001                	nop
8000830a:	40f2                	lw	ra,28(sp)
8000830c:	6105                	addi	sp,sp,32
8000830e:	8082                	ret

Disassembly of section .text.init_qeiv2_ab_pins:

80008310 <init_qeiv2_ab_pins>:
        init_qeiv2_qei0_uvw_pins();
    }
}

void init_qeiv2_ab_pins(QEIV2_Type *ptr)
{
80008310:	1101                	addi	sp,sp,-32
80008312:	ce06                	sw	ra,28(sp)
80008314:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_QEI0) {
80008316:	4732                	lw	a4,12(sp)
80008318:	f04007b7          	lui	a5,0xf0400
8000831c:	00f71363          	bne	a4,a5,80008322 <.L296>
        init_qeiv2_qei0_ab_pins();
80008320:	3ce1                	jal	80007df8 <init_qeiv2_qei0_ab_pins>

80008322 <.L296>:
    }
}
80008322:	0001                	nop
80008324:	40f2                	lw	ra,28(sp)
80008326:	6105                	addi	sp,sp,32
80008328:	8082                	ret

Disassembly of section .text.uart_modem_config:

8000832a <uart_modem_config>:
 *
 * @param [in] ptr UART base address
 * @param config Pointer to modem config struct
 */
static inline void uart_modem_config(UART_Type *ptr, uart_modem_config_t *config)
{
8000832a:	1141                	addi	sp,sp,-16
8000832c:	c62a                	sw	a0,12(sp)
8000832e:	c42e                	sw	a1,8(sp)
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
80008330:	47a2                	lw	a5,8(sp)
80008332:	0007c783          	lbu	a5,0(a5) # f0400000 <__AHB_SRAM_segment_end__+0x1f8000>
80008336:	0796                	slli	a5,a5,0x5
80008338:	0207f713          	andi	a4,a5,32
        | UART_MCR_LOOP_SET(config->loop_back_en)
8000833c:	47a2                	lw	a5,8(sp)
8000833e:	0017c783          	lbu	a5,1(a5)
80008342:	0792                	slli	a5,a5,0x4
80008344:	8bc1                	andi	a5,a5,16
80008346:	8f5d                	or	a4,a4,a5
        | UART_MCR_RTS_SET(!config->set_rts_high);
80008348:	47a2                	lw	a5,8(sp)
8000834a:	0027c783          	lbu	a5,2(a5)
8000834e:	0017c793          	xori	a5,a5,1
80008352:	0ff7f793          	zext.b	a5,a5
80008356:	0786                	slli	a5,a5,0x1
80008358:	8b89                	andi	a5,a5,2
8000835a:	8f5d                	or	a4,a4,a5
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
8000835c:	47b2                	lw	a5,12(sp)
8000835e:	db98                	sw	a4,48(a5)
}
80008360:	0001                	nop
80008362:	0141                	addi	sp,sp,16
80008364:	8082                	ret

Disassembly of section .text.uart_disable_irq:

80008366 <uart_disable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be disabled
 */
static inline void uart_disable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80008366:	1141                	addi	sp,sp,-16
80008368:	c62a                	sw	a0,12(sp)
8000836a:	c42e                	sw	a1,8(sp)
    ptr->IER &= ~irq_mask;
8000836c:	47b2                	lw	a5,12(sp)
8000836e:	53d8                	lw	a4,36(a5)
80008370:	47a2                	lw	a5,8(sp)
80008372:	fff7c793          	not	a5,a5
80008376:	8f7d                	and	a4,a4,a5
80008378:	47b2                	lw	a5,12(sp)
8000837a:	d3d8                	sw	a4,36(a5)
}
8000837c:	0001                	nop
8000837e:	0141                	addi	sp,sp,16
80008380:	8082                	ret

Disassembly of section .text.uart_enable_irq:

80008382 <uart_enable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be enabled
 */
static inline void uart_enable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80008382:	1141                	addi	sp,sp,-16
80008384:	c62a                	sw	a0,12(sp)
80008386:	c42e                	sw	a1,8(sp)
    ptr->IER |= irq_mask;
80008388:	47b2                	lw	a5,12(sp)
8000838a:	53d8                	lw	a4,36(a5)
8000838c:	47a2                	lw	a5,8(sp)
8000838e:	8f5d                	or	a4,a4,a5
80008390:	47b2                	lw	a5,12(sp)
80008392:	d3d8                	sw	a4,36(a5)
}
80008394:	0001                	nop
80008396:	0141                	addi	sp,sp,16
80008398:	8082                	ret

Disassembly of section .text.uart_default_config:

8000839a <uart_default_config>:
{
8000839a:	1141                	addi	sp,sp,-16
8000839c:	c62a                	sw	a0,12(sp)
8000839e:	c42e                	sw	a1,8(sp)
    config->baudrate = 115200;
800083a0:	47a2                	lw	a5,8(sp)
800083a2:	6771                	lui	a4,0x1c
800083a4:	20070713          	addi	a4,a4,512 # 1c200 <__FLASH_segment_used_size__+0x141f8>
800083a8:	c3d8                	sw	a4,4(a5)
    config->word_length = word_length_8_bits;
800083aa:	47a2                	lw	a5,8(sp)
800083ac:	470d                	li	a4,3
800083ae:	00e784a3          	sb	a4,9(a5)
    config->parity = parity_none;
800083b2:	47a2                	lw	a5,8(sp)
800083b4:	00078523          	sb	zero,10(a5)
    config->num_of_stop_bits = stop_bits_1;
800083b8:	47a2                	lw	a5,8(sp)
800083ba:	00078423          	sb	zero,8(a5)
    config->fifo_enable = true;
800083be:	47a2                	lw	a5,8(sp)
800083c0:	4705                	li	a4,1
800083c2:	00e78723          	sb	a4,14(a5)
    config->rx_fifo_level = uart_rx_fifo_trg_not_empty;
800083c6:	47a2                	lw	a5,8(sp)
800083c8:	00078623          	sb	zero,12(a5)
    config->tx_fifo_level = uart_tx_fifo_trg_not_full;
800083cc:	47a2                	lw	a5,8(sp)
800083ce:	477d                	li	a4,31
800083d0:	00e785a3          	sb	a4,11(a5)
    config->dma_enable = false;
800083d4:	47a2                	lw	a5,8(sp)
800083d6:	000786a3          	sb	zero,13(a5)
    config->modem_config.auto_flow_ctrl_en = false;
800083da:	47a2                	lw	a5,8(sp)
800083dc:	000787a3          	sb	zero,15(a5)
    config->modem_config.loop_back_en = false;
800083e0:	47a2                	lw	a5,8(sp)
800083e2:	00078823          	sb	zero,16(a5)
    config->modem_config.set_rts_high = false;
800083e6:	47a2                	lw	a5,8(sp)
800083e8:	000788a3          	sb	zero,17(a5)
    config->rxidle_config.detect_enable = false;
800083ec:	47a2                	lw	a5,8(sp)
800083ee:	00078923          	sb	zero,18(a5)
    config->rxidle_config.detect_irq_enable = false;
800083f2:	47a2                	lw	a5,8(sp)
800083f4:	000789a3          	sb	zero,19(a5)
    config->rxidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
800083f8:	47a2                	lw	a5,8(sp)
800083fa:	00078a23          	sb	zero,20(a5)
    config->rxidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
800083fe:	47a2                	lw	a5,8(sp)
80008400:	4729                	li	a4,10
80008402:	00e78aa3          	sb	a4,21(a5)
    config->txidle_config.detect_enable = false;
80008406:	47a2                	lw	a5,8(sp)
80008408:	00078b23          	sb	zero,22(a5)
    config->txidle_config.detect_irq_enable = false;
8000840c:	47a2                	lw	a5,8(sp)
8000840e:	00078ba3          	sb	zero,23(a5)
    config->txidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80008412:	47a2                	lw	a5,8(sp)
80008414:	00078c23          	sb	zero,24(a5)
    config->txidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80008418:	47a2                	lw	a5,8(sp)
8000841a:	4729                	li	a4,10
8000841c:	00e78ca3          	sb	a4,25(a5)
    config->rx_enable = true;
80008420:	47a2                	lw	a5,8(sp)
80008422:	4705                	li	a4,1
80008424:	00e78d23          	sb	a4,26(a5)
}
80008428:	0001                	nop
8000842a:	0141                	addi	sp,sp,16
8000842c:	8082                	ret

Disassembly of section .text.uart_calculate_baudrate:

8000842e <uart_calculate_baudrate>:
{
8000842e:	711d                	addi	sp,sp,-96
80008430:	ce86                	sw	ra,92(sp)
80008432:	cca2                	sw	s0,88(sp)
80008434:	caa6                	sw	s1,84(sp)
80008436:	c8ca                	sw	s2,80(sp)
80008438:	c6ce                	sw	s3,76(sp)
8000843a:	c4d2                	sw	s4,72(sp)
8000843c:	c2d6                	sw	s5,68(sp)
8000843e:	c0da                	sw	s6,64(sp)
80008440:	de5e                	sw	s7,60(sp)
80008442:	dc62                	sw	s8,56(sp)
80008444:	da66                	sw	s9,52(sp)
80008446:	c62a                	sw	a0,12(sp)
80008448:	c42e                	sw	a1,8(sp)
8000844a:	c232                	sw	a2,4(sp)
8000844c:	c036                	sw	a3,0(sp)
    if ((div_out == NULL) || (!freq) || (!baudrate)
8000844e:	4692                	lw	a3,4(sp)
80008450:	ca9d                	beqz	a3,80008486 <.L6>
80008452:	46b2                	lw	a3,12(sp)
80008454:	ca8d                	beqz	a3,80008486 <.L6>
80008456:	46a2                	lw	a3,8(sp)
80008458:	c69d                	beqz	a3,80008486 <.L6>
            || (baudrate < HPM_UART_MINIMUM_BAUDRATE)
8000845a:	4622                	lw	a2,8(sp)
8000845c:	0c700693          	li	a3,199
80008460:	02c6f363          	bgeu	a3,a2,80008486 <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MIN < baudrate * HPM_UART_OSC_MIN)
80008464:	46a2                	lw	a3,8(sp)
80008466:	068e                	slli	a3,a3,0x3
80008468:	4632                	lw	a2,12(sp)
8000846a:	00d66e63          	bltu	a2,a3,80008486 <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MAX > (baudrate * HPM_UART_OSC_MAX))) {
8000846e:	4632                	lw	a2,12(sp)
80008470:	800086b7          	lui	a3,0x80008
80008474:	0685                	addi	a3,a3,1 # 80008001 <board_print_clock_freq+0x115>
80008476:	02d636b3          	mulhu	a3,a2,a3
8000847a:	00f6d613          	srli	a2,a3,0xf
8000847e:	46a2                	lw	a3,8(sp)
80008480:	0696                	slli	a3,a3,0x5
80008482:	00c6f463          	bgeu	a3,a2,8000848a <.L7>

80008486 <.L6>:
        return 0;
80008486:	4781                	li	a5,0
80008488:	a2fd                	j	80008676 <.L8>

8000848a <.L7>:
    tmp = ((uint64_t)freq * HPM_UART_BAUDRATE_SCALE) / baudrate;
8000848a:	46b2                	lw	a3,12(sp)
8000848c:	8736                	mv	a4,a3
8000848e:	4781                	li	a5,0
80008490:	3e800693          	li	a3,1000
80008494:	02d78633          	mul	a2,a5,a3
80008498:	4681                	li	a3,0
8000849a:	02d706b3          	mul	a3,a4,a3
8000849e:	9636                	add	a2,a2,a3
800084a0:	3e800693          	li	a3,1000
800084a4:	02d705b3          	mul	a1,a4,a3
800084a8:	02d738b3          	mulhu	a7,a4,a3
800084ac:	882e                	mv	a6,a1
800084ae:	011607b3          	add	a5,a2,a7
800084b2:	88be                	mv	a7,a5
800084b4:	47a2                	lw	a5,8(sp)
800084b6:	833e                	mv	t1,a5
800084b8:	4381                	li	t2,0
800084ba:	861a                	mv	a2,t1
800084bc:	869e                	mv	a3,t2
800084be:	8542                	mv	a0,a6
800084c0:	85c6                	mv	a1,a7
800084c2:	598010ef          	jal	80009a5a <__udivdi3>
800084c6:	872a                	mv	a4,a0
800084c8:	87ae                	mv	a5,a1
800084ca:	d03a                	sw	a4,32(sp)
800084cc:	d23e                	sw	a5,36(sp)
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
800084ce:	47a1                	li	a5,8
800084d0:	d63e                	sw	a5,44(sp)
800084d2:	aa61                	j	8000866a <.L9>

800084d4 <.L21>:
        delta = 0;
800084d4:	d402                	sw	zero,40(sp)
        div = (uint32_t)((tmp + osc * (HPM_UART_BAUDRATE_SCALE / 2)) / (osc * HPM_UART_BAUDRATE_SCALE));
800084d6:	5732                	lw	a4,44(sp)
800084d8:	87ba                	mv	a5,a4
800084da:	078a                	slli	a5,a5,0x2
800084dc:	97ba                	add	a5,a5,a4
800084de:	00279713          	slli	a4,a5,0x2
800084e2:	97ba                	add	a5,a5,a4
800084e4:	00279713          	slli	a4,a5,0x2
800084e8:	97ba                	add	a5,a5,a4
800084ea:	078a                	slli	a5,a5,0x2
800084ec:	843e                	mv	s0,a5
800084ee:	4481                	li	s1,0
800084f0:	5602                	lw	a2,32(sp)
800084f2:	5692                	lw	a3,36(sp)
800084f4:	00c40733          	add	a4,s0,a2
800084f8:	85ba                	mv	a1,a4
800084fa:	0085b5b3          	sltu	a1,a1,s0
800084fe:	00d487b3          	add	a5,s1,a3
80008502:	00f586b3          	add	a3,a1,a5
80008506:	87b6                	mv	a5,a3
80008508:	853a                	mv	a0,a4
8000850a:	85be                	mv	a1,a5
8000850c:	5732                	lw	a4,44(sp)
8000850e:	87ba                	mv	a5,a4
80008510:	078a                	slli	a5,a5,0x2
80008512:	97ba                	add	a5,a5,a4
80008514:	00279713          	slli	a4,a5,0x2
80008518:	97ba                	add	a5,a5,a4
8000851a:	00279713          	slli	a4,a5,0x2
8000851e:	97ba                	add	a5,a5,a4
80008520:	078e                	slli	a5,a5,0x3
80008522:	8b3e                	mv	s6,a5
80008524:	4b81                	li	s7,0
80008526:	865a                	mv	a2,s6
80008528:	86de                	mv	a3,s7
8000852a:	530010ef          	jal	80009a5a <__udivdi3>
8000852e:	872a                	mv	a4,a0
80008530:	87ae                	mv	a5,a1
80008532:	ce3a                	sw	a4,28(sp)
        if (div < HPM_UART_BAUDRATE_DIV_MIN || div > HPM_UART_BAUDRATE_DIV_MAX) {
80008534:	47f2                	lw	a5,28(sp)
80008536:	12078463          	beqz	a5,8000865e <.L24>
8000853a:	4772                	lw	a4,28(sp)
8000853c:	67c1                	lui	a5,0x10
8000853e:	12f77063          	bgeu	a4,a5,8000865e <.L24>
        if ((div * osc * HPM_UART_BAUDRATE_SCALE) > tmp) {
80008542:	4772                	lw	a4,28(sp)
80008544:	57b2                	lw	a5,44(sp)
80008546:	02f70733          	mul	a4,a4,a5
8000854a:	87ba                	mv	a5,a4
8000854c:	078a                	slli	a5,a5,0x2
8000854e:	97ba                	add	a5,a5,a4
80008550:	00279713          	slli	a4,a5,0x2
80008554:	97ba                	add	a5,a5,a4
80008556:	00279713          	slli	a4,a5,0x2
8000855a:	97ba                	add	a5,a5,a4
8000855c:	078e                	slli	a5,a5,0x3
8000855e:	893e                	mv	s2,a5
80008560:	4981                	li	s3,0
80008562:	5792                	lw	a5,36(sp)
80008564:	874e                	mv	a4,s3
80008566:	00e7ea63          	bltu	a5,a4,8000857a <.L22>
8000856a:	5792                	lw	a5,36(sp)
8000856c:	874e                	mv	a4,s3
8000856e:	02e79a63          	bne	a5,a4,800085a2 <.L13>
80008572:	5782                	lw	a5,32(sp)
80008574:	874a                	mv	a4,s2
80008576:	02e7f663          	bgeu	a5,a4,800085a2 <.L13>

8000857a <.L22>:
            delta = (uint32_t)((div * osc * HPM_UART_BAUDRATE_SCALE) - tmp);
8000857a:	4772                	lw	a4,28(sp)
8000857c:	57b2                	lw	a5,44(sp)
8000857e:	02f70733          	mul	a4,a4,a5
80008582:	87ba                	mv	a5,a4
80008584:	078a                	slli	a5,a5,0x2
80008586:	97ba                	add	a5,a5,a4
80008588:	00279713          	slli	a4,a5,0x2
8000858c:	97ba                	add	a5,a5,a4
8000858e:	00279713          	slli	a4,a5,0x2
80008592:	97ba                	add	a5,a5,a4
80008594:	078e                	slli	a5,a5,0x3
80008596:	873e                	mv	a4,a5
80008598:	5782                	lw	a5,32(sp)
8000859a:	40f707b3          	sub	a5,a4,a5
8000859e:	d43e                	sw	a5,40(sp)
800085a0:	a8b9                	j	800085fe <.L15>

800085a2 <.L13>:
        } else if ((div * osc * HPM_UART_BAUDRATE_SCALE) < tmp) {
800085a2:	4772                	lw	a4,28(sp)
800085a4:	57b2                	lw	a5,44(sp)
800085a6:	02f70733          	mul	a4,a4,a5
800085aa:	87ba                	mv	a5,a4
800085ac:	078a                	slli	a5,a5,0x2
800085ae:	97ba                	add	a5,a5,a4
800085b0:	00279713          	slli	a4,a5,0x2
800085b4:	97ba                	add	a5,a5,a4
800085b6:	00279713          	slli	a4,a5,0x2
800085ba:	97ba                	add	a5,a5,a4
800085bc:	078e                	slli	a5,a5,0x3
800085be:	8a3e                	mv	s4,a5
800085c0:	4a81                	li	s5,0
800085c2:	5792                	lw	a5,36(sp)
800085c4:	8756                	mv	a4,s5
800085c6:	00f76a63          	bltu	a4,a5,800085da <.L23>
800085ca:	5792                	lw	a5,36(sp)
800085cc:	8756                	mv	a4,s5
800085ce:	02e79863          	bne	a5,a4,800085fe <.L15>
800085d2:	5782                	lw	a5,32(sp)
800085d4:	8752                	mv	a4,s4
800085d6:	02f77463          	bgeu	a4,a5,800085fe <.L15>

800085da <.L23>:
            delta = (uint32_t)(tmp - (div * osc * HPM_UART_BAUDRATE_SCALE));
800085da:	5682                	lw	a3,32(sp)
800085dc:	4772                	lw	a4,28(sp)
800085de:	57b2                	lw	a5,44(sp)
800085e0:	02f70733          	mul	a4,a4,a5
800085e4:	87ba                	mv	a5,a4
800085e6:	078a                	slli	a5,a5,0x2
800085e8:	97ba                	add	a5,a5,a4
800085ea:	00279713          	slli	a4,a5,0x2
800085ee:	97ba                	add	a5,a5,a4
800085f0:	00279713          	slli	a4,a5,0x2
800085f4:	97ba                	add	a5,a5,a4
800085f6:	078e                	slli	a5,a5,0x3
800085f8:	40f687b3          	sub	a5,a3,a5
800085fc:	d43e                	sw	a5,40(sp)

800085fe <.L15>:
        if (delta && (((delta * 100) / tmp) > HPM_UART_BAUDRATE_TOLERANCE)) {
800085fe:	57a2                	lw	a5,40(sp)
80008600:	cb95                	beqz	a5,80008634 <.L17>
80008602:	5722                	lw	a4,40(sp)
80008604:	87ba                	mv	a5,a4
80008606:	078a                	slli	a5,a5,0x2
80008608:	97ba                	add	a5,a5,a4
8000860a:	00279713          	slli	a4,a5,0x2
8000860e:	97ba                	add	a5,a5,a4
80008610:	078a                	slli	a5,a5,0x2
80008612:	8c3e                	mv	s8,a5
80008614:	4c81                	li	s9,0
80008616:	5602                	lw	a2,32(sp)
80008618:	5692                	lw	a3,36(sp)
8000861a:	8562                	mv	a0,s8
8000861c:	85e6                	mv	a1,s9
8000861e:	43c010ef          	jal	80009a5a <__udivdi3>
80008622:	872a                	mv	a4,a0
80008624:	87ae                	mv	a5,a1
80008626:	86be                	mv	a3,a5
80008628:	ee8d                	bnez	a3,80008662 <.L25>
8000862a:	86be                	mv	a3,a5
8000862c:	e681                	bnez	a3,80008634 <.L17>
8000862e:	478d                	li	a5,3
80008630:	02e7e963          	bltu	a5,a4,80008662 <.L25>

80008634 <.L17>:
            *div_out = div;
80008634:	47f2                	lw	a5,28(sp)
80008636:	0807c733          	zext.h	a4,a5
8000863a:	4792                	lw	a5,4(sp)
8000863c:	00e79023          	sh	a4,0(a5) # 10000 <__FLASH_segment_used_size__+0x7ff8>
            *osc_out = (osc == HPM_UART_OSC_MAX) ? 0 : osc; /* osc == 0 in bitfield, oversample rate is 32 */
80008640:	5732                	lw	a4,44(sp)
80008642:	02000793          	li	a5,32
80008646:	00f70663          	beq	a4,a5,80008652 <.L19>
8000864a:	57b2                	lw	a5,44(sp)
8000864c:	0ff7f793          	zext.b	a5,a5
80008650:	a011                	j	80008654 <.L20>

80008652 <.L19>:
80008652:	4781                	li	a5,0

80008654 <.L20>:
80008654:	4702                	lw	a4,0(sp)
80008656:	00f70023          	sb	a5,0(a4)
            return true;
8000865a:	4785                	li	a5,1
8000865c:	a829                	j	80008676 <.L8>

8000865e <.L24>:
            continue;
8000865e:	0001                	nop
80008660:	a011                	j	80008664 <.L12>

80008662 <.L25>:
            continue;
80008662:	0001                	nop

80008664 <.L12>:
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
80008664:	57b2                	lw	a5,44(sp)
80008666:	0789                	addi	a5,a5,2
80008668:	d63e                	sw	a5,44(sp)

8000866a <.L9>:
8000866a:	5732                	lw	a4,44(sp)
8000866c:	02000793          	li	a5,32
80008670:	e6e7f2e3          	bgeu	a5,a4,800084d4 <.L21>
    return false;
80008674:	4781                	li	a5,0

80008676 <.L8>:
}
80008676:	853e                	mv	a0,a5
80008678:	40f6                	lw	ra,92(sp)
8000867a:	4466                	lw	s0,88(sp)
8000867c:	44d6                	lw	s1,84(sp)
8000867e:	4946                	lw	s2,80(sp)
80008680:	49b6                	lw	s3,76(sp)
80008682:	4a26                	lw	s4,72(sp)
80008684:	4a96                	lw	s5,68(sp)
80008686:	4b06                	lw	s6,64(sp)
80008688:	5bf2                	lw	s7,60(sp)
8000868a:	5c62                	lw	s8,56(sp)
8000868c:	5cd2                	lw	s9,52(sp)
8000868e:	6125                	addi	sp,sp,96
80008690:	8082                	ret

Disassembly of section .text.uart_flush:

80008692 <uart_flush>:
{
80008692:	1101                	addi	sp,sp,-32
80008694:	c62a                	sw	a0,12(sp)
    uint32_t retry = 0;
80008696:	ce02                	sw	zero,28(sp)
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80008698:	a811                	j	800086ac <.L60>

8000869a <.L63>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
8000869a:	4772                	lw	a4,28(sp)
8000869c:	6785                	lui	a5,0x1
8000869e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
800086a2:	00e7eb63          	bltu	a5,a4,800086b8 <.L66>
        retry++;
800086a6:	47f2                	lw	a5,28(sp)
800086a8:	0785                	addi	a5,a5,1
800086aa:	ce3e                	sw	a5,28(sp)

800086ac <.L60>:
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
800086ac:	47b2                	lw	a5,12(sp)
800086ae:	5bdc                	lw	a5,52(a5)
800086b0:	0407f793          	andi	a5,a5,64
800086b4:	d3fd                	beqz	a5,8000869a <.L63>
800086b6:	a011                	j	800086ba <.L62>

800086b8 <.L66>:
            break;
800086b8:	0001                	nop

800086ba <.L62>:
    if (retry > HPM_UART_DRV_RETRY_COUNT) {
800086ba:	4772                	lw	a4,28(sp)
800086bc:	6785                	lui	a5,0x1
800086be:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
800086c2:	00e7f463          	bgeu	a5,a4,800086ca <.L64>
        return status_timeout;
800086c6:	478d                	li	a5,3
800086c8:	a011                	j	800086cc <.L65>

800086ca <.L64>:
    return status_success;
800086ca:	4781                	li	a5,0

800086cc <.L65>:
}
800086cc:	853e                	mv	a0,a5
800086ce:	6105                	addi	sp,sp,32
800086d0:	8082                	ret

Disassembly of section .text.uart_init_rxline_idle_detection:

800086d2 <uart_init_rxline_idle_detection>:
{
800086d2:	1101                	addi	sp,sp,-32
800086d4:	ce06                	sw	ra,28(sp)
800086d6:	c62a                	sw	a0,12(sp)
800086d8:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_RX_IDLE_EN_MASK
800086da:	47b2                	lw	a5,12(sp)
800086dc:	43dc                	lw	a5,4(a5)
800086de:	c007f713          	andi	a4,a5,-1024
800086e2:	47b2                	lw	a5,12(sp)
800086e4:	c3d8                	sw	a4,4(a5)
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
800086e6:	47b2                	lw	a5,12(sp)
800086e8:	43d8                	lw	a4,4(a5)
800086ea:	00814783          	lbu	a5,8(sp)
800086ee:	07a2                	slli	a5,a5,0x8
800086f0:	1007f793          	andi	a5,a5,256
                    | UART_IDLE_CFG_RX_IDLE_THR_SET(rxidle_config.threshold)
800086f4:	00b14683          	lbu	a3,11(sp)
800086f8:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_RX_IDLE_COND_SET(rxidle_config.idle_cond);
800086fa:	00a14783          	lbu	a5,10(sp)
800086fe:	07a6                	slli	a5,a5,0x9
80008700:	2007f793          	andi	a5,a5,512
80008704:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80008706:	8f5d                	or	a4,a4,a5
80008708:	47b2                	lw	a5,12(sp)
8000870a:	c3d8                	sw	a4,4(a5)
    if (rxidle_config.detect_irq_enable) {
8000870c:	00914783          	lbu	a5,9(sp)
80008710:	c791                	beqz	a5,8000871c <.L93>
        uart_enable_irq(ptr, uart_intr_rx_line_idle);
80008712:	800005b7          	lui	a1,0x80000
80008716:	4532                	lw	a0,12(sp)
80008718:	31ad                	jal	80008382 <uart_enable_irq>
8000871a:	a029                	j	80008724 <.L94>

8000871c <.L93>:
        uart_disable_irq(ptr, uart_intr_rx_line_idle);
8000871c:	800005b7          	lui	a1,0x80000
80008720:	4532                	lw	a0,12(sp)
80008722:	3191                	jal	80008366 <uart_disable_irq>

80008724 <.L94>:
    return status_success;
80008724:	4781                	li	a5,0
}
80008726:	853e                	mv	a0,a5
80008728:	40f2                	lw	ra,28(sp)
8000872a:	6105                	addi	sp,sp,32
8000872c:	8082                	ret

Disassembly of section .text.write_pmp_cfg:

8000872e <write_pmp_cfg>:
{
8000872e:	1141                	addi	sp,sp,-16
80008730:	c62a                	sw	a0,12(sp)
80008732:	c42e                	sw	a1,8(sp)
    switch (idx) {
80008734:	4722                	lw	a4,8(sp)
80008736:	478d                	li	a5,3
80008738:	04f70163          	beq	a4,a5,8000877a <.L11>
8000873c:	4722                	lw	a4,8(sp)
8000873e:	478d                	li	a5,3
80008740:	04e7e163          	bltu	a5,a4,80008782 <.L17>
80008744:	4722                	lw	a4,8(sp)
80008746:	4789                	li	a5,2
80008748:	02f70563          	beq	a4,a5,80008772 <.L13>
8000874c:	4722                	lw	a4,8(sp)
8000874e:	4789                	li	a5,2
80008750:	02e7e963          	bltu	a5,a4,80008782 <.L17>
80008754:	47a2                	lw	a5,8(sp)
80008756:	c791                	beqz	a5,80008762 <.L14>
80008758:	4722                	lw	a4,8(sp)
8000875a:	4785                	li	a5,1
8000875c:	00f70763          	beq	a4,a5,8000876a <.L15>
        break;
80008760:	a00d                	j	80008782 <.L17>

80008762 <.L14>:
        write_csr(CSR_PMPCFG0, value);
80008762:	47b2                	lw	a5,12(sp)
80008764:	3a079073          	csrw	pmpcfg0,a5
        break;
80008768:	a831                	j	80008784 <.L16>

8000876a <.L15>:
        write_csr(CSR_PMPCFG1, value);
8000876a:	47b2                	lw	a5,12(sp)
8000876c:	3a179073          	csrw	pmpcfg1,a5
        break;
80008770:	a811                	j	80008784 <.L16>

80008772 <.L13>:
        write_csr(CSR_PMPCFG2, value);
80008772:	47b2                	lw	a5,12(sp)
80008774:	3a279073          	csrw	pmpcfg2,a5
        break;
80008778:	a031                	j	80008784 <.L16>

8000877a <.L11>:
        write_csr(CSR_PMPCFG3, value);
8000877a:	47b2                	lw	a5,12(sp)
8000877c:	3a379073          	csrw	pmpcfg3,a5
        break;
80008780:	a011                	j	80008784 <.L16>

80008782 <.L17>:
        break;
80008782:	0001                	nop

80008784 <.L16>:
}
80008784:	0001                	nop
80008786:	0141                	addi	sp,sp,16
80008788:	8082                	ret

Disassembly of section .text.write_pma_cfg:

8000878a <write_pma_cfg>:
{
8000878a:	1141                	addi	sp,sp,-16
8000878c:	c62a                	sw	a0,12(sp)
8000878e:	c42e                	sw	a1,8(sp)
    switch (idx) {
80008790:	4722                	lw	a4,8(sp)
80008792:	478d                	li	a5,3
80008794:	04f70163          	beq	a4,a5,800087d6 <.L82>
80008798:	4722                	lw	a4,8(sp)
8000879a:	478d                	li	a5,3
8000879c:	04e7e163          	bltu	a5,a4,800087de <.L88>
800087a0:	4722                	lw	a4,8(sp)
800087a2:	4789                	li	a5,2
800087a4:	02f70563          	beq	a4,a5,800087ce <.L84>
800087a8:	4722                	lw	a4,8(sp)
800087aa:	4789                	li	a5,2
800087ac:	02e7e963          	bltu	a5,a4,800087de <.L88>
800087b0:	47a2                	lw	a5,8(sp)
800087b2:	c791                	beqz	a5,800087be <.L85>
800087b4:	4722                	lw	a4,8(sp)
800087b6:	4785                	li	a5,1
800087b8:	00f70763          	beq	a4,a5,800087c6 <.L86>
        break;
800087bc:	a00d                	j	800087de <.L88>

800087be <.L85>:
        write_csr(CSR_PMACFG0, value);
800087be:	47b2                	lw	a5,12(sp)
800087c0:	bc079073          	csrw	0xbc0,a5
        break;
800087c4:	a831                	j	800087e0 <.L87>

800087c6 <.L86>:
        write_csr(CSR_PMACFG1, value);
800087c6:	47b2                	lw	a5,12(sp)
800087c8:	bc179073          	csrw	0xbc1,a5
        break;
800087cc:	a811                	j	800087e0 <.L87>

800087ce <.L84>:
        write_csr(CSR_PMACFG2, value);
800087ce:	47b2                	lw	a5,12(sp)
800087d0:	bc279073          	csrw	0xbc2,a5
        break;
800087d4:	a031                	j	800087e0 <.L87>

800087d6 <.L82>:
        write_csr(CSR_PMACFG3, value);
800087d6:	47b2                	lw	a5,12(sp)
800087d8:	bc379073          	csrw	0xbc3,a5
        break;
800087dc:	a011                	j	800087e0 <.L87>

800087de <.L88>:
        break;
800087de:	0001                	nop

800087e0 <.L87>:
}
800087e0:	0001                	nop
800087e2:	0141                	addi	sp,sp,16
800087e4:	8082                	ret

Disassembly of section .text.pmp_config:

800087e6 <pmp_config>:

    return status;
}

hpm_stat_t pmp_config(const pmp_entry_t *entry, uint32_t num_of_entries)
{
800087e6:	7139                	addi	sp,sp,-64
800087e8:	de06                	sw	ra,60(sp)
800087ea:	c62a                	sw	a0,12(sp)
800087ec:	c42e                	sw	a1,8(sp)
    hpm_stat_t status = status_invalid_argument;
800087ee:	4789                	li	a5,2
800087f0:	d63e                	sw	a5,44(sp)
    do {
        HPM_BREAK_IF((entry == NULL) || (num_of_entries < 1U) || (num_of_entries > PMP_ENTRY_MAX));
800087f2:	47b2                	lw	a5,12(sp)
800087f4:	0e078463          	beqz	a5,800088dc <.L142>
800087f8:	47a2                	lw	a5,8(sp)
800087fa:	c3ed                	beqz	a5,800088dc <.L142>
800087fc:	4722                	lw	a4,8(sp)
800087fe:	47c1                	li	a5,16
80008800:	0ce7ee63          	bltu	a5,a4,800088dc <.L142>

        status = status_success;
80008804:	d602                	sw	zero,44(sp)

80008806 <.LBB47>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
80008806:	d402                	sw	zero,40(sp)
80008808:	a0d1                	j	800088cc <.L143>

8000880a <.L146>:
            uint32_t idx = i / 4;
8000880a:	57a2                	lw	a5,40(sp)
8000880c:	8389                	srli	a5,a5,0x2
8000880e:	d23e                	sw	a5,36(sp)
            uint32_t offset = (i * 8) & 0x1F;
80008810:	57a2                	lw	a5,40(sp)
80008812:	078e                	slli	a5,a5,0x3
80008814:	8be1                	andi	a5,a5,24
80008816:	d03e                	sw	a5,32(sp)
            uint32_t pmp_cfg = read_pmp_cfg(idx);
80008818:	5512                	lw	a0,36(sp)
8000881a:	9c7fc0ef          	jal	800051e0 <read_pmp_cfg>
8000881e:	ce2a                	sw	a0,28(sp)

            /* Check if the PMP entry is locked */
            uint32_t pmpi_cfg = (pmp_cfg & (0xFFUL << offset)) >> offset;
80008820:	5782                	lw	a5,32(sp)
80008822:	0ff00713          	li	a4,255
80008826:	00f71733          	sll	a4,a4,a5
8000882a:	47f2                	lw	a5,28(sp)
8000882c:	8f7d                	and	a4,a4,a5
8000882e:	5782                	lw	a5,32(sp)
80008830:	00f757b3          	srl	a5,a4,a5
80008834:	cc3e                	sw	a5,24(sp)
            if ((pmpi_cfg & PMP_REG_LOCK_MASK) != 0) {
80008836:	47e2                	lw	a5,24(sp)
80008838:	0807f793          	andi	a5,a5,128
8000883c:	c781                	beqz	a5,80008844 <.L144>
                status = status_fail;
8000883e:	4785                	li	a5,1
80008840:	d63e                	sw	a5,44(sp)
                break;
80008842:	a849                	j	800088d4 <.L145>

80008844 <.L144>:
            }

            pmp_cfg &= ~(0xFFUL << offset);
80008844:	5782                	lw	a5,32(sp)
80008846:	0ff00713          	li	a4,255
8000884a:	00f717b3          	sll	a5,a4,a5
8000884e:	fff7c793          	not	a5,a5
80008852:	4772                	lw	a4,28(sp)
80008854:	8ff9                	and	a5,a5,a4
80008856:	ce3e                	sw	a5,28(sp)
            pmp_cfg |= ((uint32_t)entry->pmp_cfg.val) << offset;
80008858:	47b2                	lw	a5,12(sp)
8000885a:	0007c783          	lbu	a5,0(a5)
8000885e:	873e                	mv	a4,a5
80008860:	5782                	lw	a5,32(sp)
80008862:	00f717b3          	sll	a5,a4,a5
80008866:	4772                	lw	a4,28(sp)
80008868:	8fd9                	or	a5,a5,a4
8000886a:	ce3e                	sw	a5,28(sp)
            write_pmp_addr(entry->pmp_addr, i);
8000886c:	47b2                	lw	a5,12(sp)
8000886e:	43dc                	lw	a5,4(a5)
80008870:	55a2                	lw	a1,40(sp)
80008872:	853e                	mv	a0,a5
80008874:	9dbfc0ef          	jal	8000524e <write_pmp_addr>
            write_pmp_cfg(pmp_cfg, idx);
80008878:	5592                	lw	a1,36(sp)
8000887a:	4572                	lw	a0,28(sp)
8000887c:	3d4d                	jal	8000872e <write_pmp_cfg>
#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
            uint32_t pma_cfg = read_pma_cfg(idx);
8000887e:	5512                	lw	a0,36(sp)
80008880:	a75fc0ef          	jal	800052f4 <read_pma_cfg>
80008884:	ca2a                	sw	a0,20(sp)
            pma_cfg &= ~(0xFFUL << offset);
80008886:	5782                	lw	a5,32(sp)
80008888:	0ff00713          	li	a4,255
8000888c:	00f717b3          	sll	a5,a4,a5
80008890:	fff7c793          	not	a5,a5
80008894:	4752                	lw	a4,20(sp)
80008896:	8ff9                	and	a5,a5,a4
80008898:	ca3e                	sw	a5,20(sp)
            pma_cfg |= ((uint32_t)entry->pma_cfg.val) << offset;
8000889a:	47b2                	lw	a5,12(sp)
8000889c:	0087c783          	lbu	a5,8(a5)
800088a0:	873e                	mv	a4,a5
800088a2:	5782                	lw	a5,32(sp)
800088a4:	00f717b3          	sll	a5,a4,a5
800088a8:	4752                	lw	a4,20(sp)
800088aa:	8fd9                	or	a5,a5,a4
800088ac:	ca3e                	sw	a5,20(sp)
            write_pma_cfg(pma_cfg, idx);
800088ae:	5592                	lw	a1,36(sp)
800088b0:	4552                	lw	a0,20(sp)
800088b2:	3de1                	jal	8000878a <write_pma_cfg>
            write_pma_addr(entry->pma_addr, i);
800088b4:	47b2                	lw	a5,12(sp)
800088b6:	47dc                	lw	a5,12(a5)
800088b8:	55a2                	lw	a1,40(sp)
800088ba:	853e                	mv	a0,a5
800088bc:	aa7fc0ef          	jal	80005362 <write_pma_addr>
#endif
            ++entry;
800088c0:	47b2                	lw	a5,12(sp)
800088c2:	07c1                	addi	a5,a5,16
800088c4:	c63e                	sw	a5,12(sp)

800088c6 <.LBE48>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
800088c6:	57a2                	lw	a5,40(sp)
800088c8:	0785                	addi	a5,a5,1
800088ca:	d43e                	sw	a5,40(sp)

800088cc <.L143>:
800088cc:	5722                	lw	a4,40(sp)
800088ce:	47a2                	lw	a5,8(sp)
800088d0:	f2f76de3          	bltu	a4,a5,8000880a <.L146>

800088d4 <.L145>:
        }

        /* Only call fencei if all entries were configured successfully */
        if (status == status_success) {
800088d4:	57b2                	lw	a5,44(sp)
800088d6:	e399                	bnez	a5,800088dc <.L142>
            fencei();
800088d8:	0000100f          	fence.i

800088dc <.L142>:
        }

    } while (false);

    return status;
800088dc:	57b2                	lw	a5,44(sp)
}
800088de:	853e                	mv	a0,a5
800088e0:	50f2                	lw	ra,60(sp)
800088e2:	6121                	addi	sp,sp,64
800088e4:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

800088e6 <pwmv2_shadow_register_lock>:
{
800088e6:	1141                	addi	sp,sp,-16
800088e8:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
800088ea:	47b2                	lw	a5,12(sp)
800088ec:	5ff8                	lw	a4,124(a5)
800088ee:	800007b7          	lui	a5,0x80000
800088f2:	8f5d                	or	a4,a4,a5
800088f4:	47b2                	lw	a5,12(sp)
800088f6:	dff8                	sw	a4,124(a5)
}
800088f8:	0001                	nop
800088fa:	0141                	addi	sp,sp,16
800088fc:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

800088fe <pwmv2_set_shadow_val>:
{
800088fe:	1141                	addi	sp,sp,-16
80008900:	c62a                	sw	a0,12(sp)
80008902:	87ae                	mv	a5,a1
80008904:	c232                	sw	a2,4(sp)
80008906:	00f105a3          	sb	a5,11(sp)
8000890a:	87b6                	mv	a5,a3
8000890c:	00f10523          	sb	a5,10(sp)
80008910:	87ba                	mv	a5,a4
80008912:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
80008916:	4792                	lw	a5,4(sp)
80008918:	00879713          	slli	a4,a5,0x8
8000891c:	00914783          	lbu	a5,9(sp)
80008920:	079e                	slli	a5,a5,0x7
80008922:	00f766b3          	or	a3,a4,a5
80008926:	00a14703          	lbu	a4,10(sp)
8000892a:	00b14783          	lbu	a5,11(sp)
8000892e:	8f55                	or	a4,a4,a3
80008930:	46b2                	lw	a3,12(sp)
80008932:	078a                	slli	a5,a5,0x2
80008934:	97b6                	add	a5,a5,a3
80008936:	c798                	sw	a4,8(a5)
}
80008938:	0001                	nop
8000893a:	0141                	addi	sp,sp,16
8000893c:	8082                	ret

Disassembly of section .text.pwmv2_set_dead_area_hrpwm:

8000893e <pwmv2_set_dead_area_hrpwm>:
{
8000893e:	1141                	addi	sp,sp,-16
80008940:	c62a                	sw	a0,12(sp)
80008942:	87ae                	mv	a5,a1
80008944:	8736                	mv	a4,a3
80008946:	00f105a3          	sb	a5,11(sp)
8000894a:	87b2                	mv	a5,a2
8000894c:	00f11423          	sh	a5,8(sp)
80008950:	87ba                	mv	a5,a4
80008952:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[chn].DEAD_AREA = PWMV2_PWM_DEAD_AREA_DEAD_AREA_SET(((uint32_t)dead_cycle << 8) | dead_hrpwm);
80008956:	00815783          	lhu	a5,8(sp)
8000895a:	00879713          	slli	a4,a5,0x8
8000895e:	00a14783          	lbu	a5,10(sp)
80008962:	00f766b3          	or	a3,a4,a5
80008966:	00b14783          	lbu	a5,11(sp)
8000896a:	01000737          	lui	a4,0x1000
8000896e:	177d                	addi	a4,a4,-1 # ffffff <__FLASH_segment_size__+0x2fff>
80008970:	8f75                	and	a4,a4,a3
80008972:	46b2                	lw	a3,12(sp)
80008974:	07c1                	addi	a5,a5,16 # 80000010 <_extram_size+0x7e000010>
80008976:	0792                	slli	a5,a5,0x4
80008978:	97b6                	add	a5,a5,a3
8000897a:	c798                	sw	a4,8(a5)
}
8000897c:	0001                	nop
8000897e:	0141                	addi	sp,sp,16
80008980:	8082                	ret

Disassembly of section .text.pwmv2_deinit:

80008982 <pwmv2_deinit>:
{
80008982:	1101                	addi	sp,sp,-32
80008984:	c62a                	sw	a0,12(sp)
    pwm_x->IRQ_EN_CMP = 0;
80008986:	47b2                	lw	a5,12(sp)
80008988:	4207a823          	sw	zero,1072(a5)
    pwm_x->IRQ_EN_RELOAD = 0;
8000898c:	47b2                	lw	a5,12(sp)
8000898e:	4207aa23          	sw	zero,1076(a5)
    pwm_x->IRQ_EN_CAP_POS = 0;
80008992:	47b2                	lw	a5,12(sp)
80008994:	4207ac23          	sw	zero,1080(a5)
    pwm_x->IRQ_EN_CAP_NEG = 0;
80008998:	47b2                	lw	a5,12(sp)
8000899a:	4207ae23          	sw	zero,1084(a5)
    pwm_x->IRQ_EN_FAULT = 0;
8000899e:	47b2                	lw	a5,12(sp)
800089a0:	4407a023          	sw	zero,1088(a5)
    pwm_x->IRQ_EN_BURSTEND = 0;
800089a4:	47b2                	lw	a5,12(sp)
800089a6:	4407a223          	sw	zero,1092(a5)
    pwm_x->IRQ_EN = 0;
800089aa:	47b2                	lw	a5,12(sp)
800089ac:	4007a223          	sw	zero,1028(a5)
    pwm_x->DMA_EN = 0;
800089b0:	47b2                	lw	a5,12(sp)
800089b2:	4807a023          	sw	zero,1152(a5)
    pwm_x->IRQ_STS = pwm_x->IRQ_STS;
800089b6:	47b2                	lw	a5,12(sp)
800089b8:	4007a703          	lw	a4,1024(a5)
800089bc:	47b2                	lw	a5,12(sp)
800089be:	40e7a023          	sw	a4,1024(a5)
    pwm_x->IRQ_STS_CMP = pwm_x->IRQ_STS_CMP;
800089c2:	47b2                	lw	a5,12(sp)
800089c4:	4107a703          	lw	a4,1040(a5)
800089c8:	47b2                	lw	a5,12(sp)
800089ca:	40e7a823          	sw	a4,1040(a5)
    pwm_x->IRQ_STS_RELOAD = pwm_x->IRQ_STS_RELOAD;
800089ce:	47b2                	lw	a5,12(sp)
800089d0:	4147a703          	lw	a4,1044(a5)
800089d4:	47b2                	lw	a5,12(sp)
800089d6:	40e7aa23          	sw	a4,1044(a5)
    pwm_x->IRQ_STS_CAP_POS = pwm_x->IRQ_STS_CAP_POS;
800089da:	47b2                	lw	a5,12(sp)
800089dc:	4187a703          	lw	a4,1048(a5)
800089e0:	47b2                	lw	a5,12(sp)
800089e2:	40e7ac23          	sw	a4,1048(a5)
    pwm_x->IRQ_STS_CAP_NEG = pwm_x->IRQ_STS_CAP_NEG;
800089e6:	47b2                	lw	a5,12(sp)
800089e8:	41c7a703          	lw	a4,1052(a5)
800089ec:	47b2                	lw	a5,12(sp)
800089ee:	40e7ae23          	sw	a4,1052(a5)
    pwm_x->IRQ_STS_FAULT = pwm_x->IRQ_STS_FAULT;
800089f2:	47b2                	lw	a5,12(sp)
800089f4:	4207a703          	lw	a4,1056(a5)
800089f8:	47b2                	lw	a5,12(sp)
800089fa:	42e7a023          	sw	a4,1056(a5)
    pwm_x->IRQ_STS_BURSTEND = pwm_x->IRQ_STS_BURSTEND;
800089fe:	47b2                	lw	a5,12(sp)
80008a00:	4247a703          	lw	a4,1060(a5)
80008a04:	47b2                	lw	a5,12(sp)
80008a06:	42e7a223          	sw	a4,1060(a5)
    pwm_x->GLB_CTRL = 0;
80008a0a:	47b2                	lw	a5,12(sp)
80008a0c:	1e07a823          	sw	zero,496(a5)
    pwm_x->GLB_CTRL2 = 0;
80008a10:	47b2                	lw	a5,12(sp)
80008a12:	1e07aa23          	sw	zero,500(a5)
    pwm_x->CNT_GLBCFG = 0;
80008a16:	47b2                	lw	a5,12(sp)
80008a18:	5407a023          	sw	zero,1344(a5)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_MASK;
80008a1c:	47b2                	lw	a5,12(sp)
80008a1e:	5407a703          	lw	a4,1344(a5)
80008a22:	6785                	lui	a5,0x1
80008a24:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
80008a28:	8f5d                	or	a4,a4,a5
80008a2a:	47b2                	lw	a5,12(sp)
80008a2c:	54e7a023          	sw	a4,1344(a5)

80008a30 <.LBB2>:
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
80008a30:	00010fa3          	sb	zero,31(sp)
80008a34:	a839                	j	80008a52 <.L12>

80008a36 <.L13>:
        pwm_x->CMP[i].CFG = 0;
80008a36:	01f14783          	lbu	a5,31(sp)
80008a3a:	4732                	lw	a4,12(sp)
80008a3c:	08078793          	addi	a5,a5,128
80008a40:	0792                	slli	a5,a5,0x4
80008a42:	97ba                	add	a5,a5,a4
80008a44:	0007a023          	sw	zero,0(a5)
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
80008a48:	01f14783          	lbu	a5,31(sp)
80008a4c:	0785                	addi	a5,a5,1
80008a4e:	00f10fa3          	sb	a5,31(sp)

80008a52 <.L12>:
80008a52:	01f14703          	lbu	a4,31(sp)
80008a56:	47dd                	li	a5,23
80008a58:	fce7ffe3          	bgeu	a5,a4,80008a36 <.L13>

80008a5c <.LBB3>:
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
80008a5c:	00010f23          	sb	zero,30(sp)
80008a60:	a83d                	j	80008a9e <.L14>

80008a62 <.L15>:
        pwm_x->PWM[i].CFG0 = 0;
80008a62:	01e14783          	lbu	a5,30(sp)
80008a66:	4732                	lw	a4,12(sp)
80008a68:	07c1                	addi	a5,a5,16
80008a6a:	0792                	slli	a5,a5,0x4
80008a6c:	97ba                	add	a5,a5,a4
80008a6e:	0007a023          	sw	zero,0(a5)
        pwm_x->PWM[i].CFG1 = PWMV2_PWM_CFG1_FORCE_TIME_SET(pwm_force_none);
80008a72:	01e14783          	lbu	a5,30(sp)
80008a76:	4732                	lw	a4,12(sp)
80008a78:	07c1                	addi	a5,a5,16
80008a7a:	0792                	slli	a5,a5,0x4
80008a7c:	97ba                	add	a5,a5,a4
80008a7e:	00030737          	lui	a4,0x30
80008a82:	c3d8                	sw	a4,4(a5)
        pwm_x->PWM[i].DEAD_AREA = 0;
80008a84:	01e14783          	lbu	a5,30(sp)
80008a88:	4732                	lw	a4,12(sp)
80008a8a:	07c1                	addi	a5,a5,16
80008a8c:	0792                	slli	a5,a5,0x4
80008a8e:	97ba                	add	a5,a5,a4
80008a90:	0007a423          	sw	zero,8(a5)
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
80008a94:	01e14783          	lbu	a5,30(sp)
80008a98:	0785                	addi	a5,a5,1
80008a9a:	00f10f23          	sb	a5,30(sp)

80008a9e <.L14>:
80008a9e:	01e14703          	lbu	a4,30(sp)
80008aa2:	479d                	li	a5,7
80008aa4:	fae7ffe3          	bgeu	a5,a4,80008a62 <.L15>

80008aa8 <.LBB4>:
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
80008aa8:	00010ea3          	sb	zero,29(sp)
80008aac:	a805                	j	80008adc <.L16>

80008aae <.L17>:
        pwm_x->CAL[i].CFG0 = 0;
80008aae:	01d14783          	lbu	a5,29(sp)
80008ab2:	4732                	lw	a4,12(sp)
80008ab4:	06078793          	addi	a5,a5,96
80008ab8:	0792                	slli	a5,a5,0x4
80008aba:	97ba                	add	a5,a5,a4
80008abc:	0007a023          	sw	zero,0(a5)
        pwm_x->CAL[i].CFG1 = 0;
80008ac0:	01d14783          	lbu	a5,29(sp)
80008ac4:	4732                	lw	a4,12(sp)
80008ac6:	06078793          	addi	a5,a5,96
80008aca:	0792                	slli	a5,a5,0x4
80008acc:	97ba                	add	a5,a5,a4
80008ace:	0007a223          	sw	zero,4(a5)
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
80008ad2:	01d14783          	lbu	a5,29(sp)
80008ad6:	0785                	addi	a5,a5,1
80008ad8:	00f10ea3          	sb	a5,29(sp)

80008adc <.L16>:
80008adc:	01d14703          	lbu	a4,29(sp)
80008ae0:	47bd                	li	a5,15
80008ae2:	fce7f6e3          	bgeu	a5,a4,80008aae <.L17>

80008ae6 <.LBE4>:
}
80008ae6:	0001                	nop
80008ae8:	0001                	nop
80008aea:	6105                	addi	sp,sp,32
80008aec:	8082                	ret

Disassembly of section .text.pwmv2_config_cmp:

80008aee <pwmv2_config_cmp>:
{
80008aee:	1101                	addi	sp,sp,-32
80008af0:	ce06                	sw	ra,28(sp)
80008af2:	c62a                	sw	a0,12(sp)
80008af4:	87ae                	mv	a5,a1
80008af6:	c232                	sw	a2,4(sp)
80008af8:	00f105a3          	sb	a5,11(sp)
    pwmv2_select_cmp_source(pwm_x, index, config->cmp_source, config->cmp_source_index);
80008afc:	4792                	lw	a5,4(sp)
80008afe:	0067c703          	lbu	a4,6(a5)
80008b02:	4792                	lw	a5,4(sp)
80008b04:	0087c683          	lbu	a3,8(a5)
80008b08:	00b14783          	lbu	a5,11(sp)
80008b0c:	863a                	mv	a2,a4
80008b0e:	85be                	mv	a1,a5
80008b10:	4532                	lw	a0,12(sp)
80008b12:	9b1fc0ef          	jal	800054c2 <pwmv2_select_cmp_source>
    pwmv2_cmp_update_trig_time(pwm_x, index, config->update_trigger);
80008b16:	4792                	lw	a5,4(sp)
80008b18:	00a7c703          	lbu	a4,10(a5)
80008b1c:	00b14783          	lbu	a5,11(sp)
80008b20:	863a                	mv	a2,a4
80008b22:	85be                	mv	a1,a5
80008b24:	4532                	lw	a0,12(sp)
80008b26:	94bfc0ef          	jal	80005470 <pwmv2_cmp_update_trig_time>
    if (config->update_trigger == pwm_shadow_register_update_on_trigmux) {
80008b2a:	4792                	lw	a5,4(sp)
80008b2c:	00a7c703          	lbu	a4,10(a5)
80008b30:	478d                	li	a5,3
80008b32:	00f71c63          	bne	a4,a5,80008b4a <.L19>
        pwmv2_select_cmp_trigmux(pwm_x, index, config->update_trigger_index);
80008b36:	4792                	lw	a5,4(sp)
80008b38:	00b7c703          	lbu	a4,11(a5)
80008b3c:	00b14783          	lbu	a5,11(sp)
80008b40:	863a                	mv	a2,a4
80008b42:	85be                	mv	a1,a5
80008b44:	4532                	lw	a0,12(sp)
80008b46:	8d9fc0ef          	jal	8000541e <pwmv2_select_cmp_trigmux>

80008b4a <.L19>:
    if (index >= PWM_CMP_UNABLE_OUTPUT_INDEX) {
80008b4a:	00b14703          	lbu	a4,11(sp)
80008b4e:	47bd                	li	a5,15
80008b50:	00e7fc63          	bgeu	a5,a4,80008b68 <.L20>
        pwmv2_cmp_select_counter(pwm_x, index, config->cmp_source_index);
80008b54:	4792                	lw	a5,4(sp)
80008b56:	0087c703          	lbu	a4,8(a5)
80008b5a:	00b14783          	lbu	a5,11(sp)
80008b5e:	863a                	mv	a2,a4
80008b60:	85be                	mv	a1,a5
80008b62:	4532                	lw	a0,12(sp)
80008b64:	9bdfc0ef          	jal	80005520 <pwmv2_cmp_select_counter>

80008b68 <.L20>:
    if (config->cmp_source == cmp_value_from_shadow_val) {
80008b68:	4792                	lw	a5,4(sp)
80008b6a:	0067c783          	lbu	a5,6(a5)
80008b6e:	e7a9                	bnez	a5,80008bb8 <.L24>
        pwmv2_shadow_register_unlock(pwm_x);
80008b70:	4532                	lw	a0,12(sp)
80008b72:	897fc0ef          	jal	80005408 <pwmv2_shadow_register_unlock>
        if (config->enable_hrcmp) {
80008b76:	4792                	lw	a5,4(sp)
80008b78:	0057c783          	lbu	a5,5(a5)
80008b7c:	c385                	beqz	a5,80008b9c <.L22>
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, config->hrcmp, config->enable_half_cmp);
80008b7e:	4792                	lw	a5,4(sp)
80008b80:	0087c583          	lbu	a1,8(a5)
80008b84:	4792                	lw	a5,4(sp)
80008b86:	4390                	lw	a2,0(a5)
80008b88:	4792                	lw	a5,4(sp)
80008b8a:	00c7c683          	lbu	a3,12(a5)
80008b8e:	4792                	lw	a5,4(sp)
80008b90:	0047c783          	lbu	a5,4(a5)
80008b94:	873e                	mv	a4,a5
80008b96:	4532                	lw	a0,12(sp)
80008b98:	339d                	jal	800088fe <pwmv2_set_shadow_val>
80008b9a:	a829                	j	80008bb4 <.L23>

80008b9c <.L22>:
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, 0, config->enable_half_cmp);
80008b9c:	4792                	lw	a5,4(sp)
80008b9e:	0087c583          	lbu	a1,8(a5)
80008ba2:	4792                	lw	a5,4(sp)
80008ba4:	4390                	lw	a2,0(a5)
80008ba6:	4792                	lw	a5,4(sp)
80008ba8:	0047c783          	lbu	a5,4(a5)
80008bac:	873e                	mv	a4,a5
80008bae:	4681                	li	a3,0
80008bb0:	4532                	lw	a0,12(sp)
80008bb2:	33b1                	jal	800088fe <pwmv2_set_shadow_val>

80008bb4 <.L23>:
        pwmv2_shadow_register_lock(pwm_x);
80008bb4:	4532                	lw	a0,12(sp)
80008bb6:	3b05                	jal	800088e6 <pwmv2_shadow_register_lock>

80008bb8 <.L24>:
}
80008bb8:	0001                	nop
80008bba:	40f2                	lw	ra,28(sp)
80008bbc:	6105                	addi	sp,sp,32
80008bbe:	8082                	ret

Disassembly of section .text.pwmv2_setup_waveform_in_pair:

80008bc0 <pwmv2_setup_waveform_in_pair>:
}

hpm_stat_t pwmv2_setup_waveform_in_pair(PWMV2_Type *pwm_x, pwm_channel_t chn,
                        pwmv2_pair_config_t *pwm_pair_config, uint8_t cmp_start_index,
                        pwmv2_cmp_config_t *cmp, uint8_t cmp_num)
{
80008bc0:	7179                	addi	sp,sp,-48
80008bc2:	d606                	sw	ra,44(sp)
80008bc4:	c62a                	sw	a0,12(sp)
80008bc6:	c232                	sw	a2,4(sp)
80008bc8:	c03a                	sw	a4,0(sp)
80008bca:	873e                	mv	a4,a5
80008bcc:	87ae                	mv	a5,a1
80008bce:	00f105a3          	sb	a5,11(sp)
80008bd2:	87b6                	mv	a5,a3
80008bd4:	00f10523          	sb	a5,10(sp)
80008bd8:	87ba                	mv	a5,a4
80008bda:	00f104a3          	sb	a5,9(sp)
    uint8_t i;

    for (i =  0; i < cmp_num; i++) {
80008bde:	00010fa3          	sb	zero,31(sp)
80008be2:	a03d                	j	80008c10 <.L34>

80008be4 <.L35>:
        pwmv2_config_cmp(pwm_x, cmp_start_index + i, &cmp[i]);
80008be4:	00a14783          	lbu	a5,10(sp)
80008be8:	873e                	mv	a4,a5
80008bea:	01f14783          	lbu	a5,31(sp)
80008bee:	97ba                	add	a5,a5,a4
80008bf0:	0ff7f693          	zext.b	a3,a5
80008bf4:	01f14783          	lbu	a5,31(sp)
80008bf8:	0792                	slli	a5,a5,0x4
80008bfa:	4702                	lw	a4,0(sp)
80008bfc:	97ba                	add	a5,a5,a4
80008bfe:	863e                	mv	a2,a5
80008c00:	85b6                	mv	a1,a3
80008c02:	4532                	lw	a0,12(sp)
80008c04:	35ed                	jal	80008aee <pwmv2_config_cmp>
    for (i =  0; i < cmp_num; i++) {
80008c06:	01f14783          	lbu	a5,31(sp)
80008c0a:	0785                	addi	a5,a5,1
80008c0c:	00f10fa3          	sb	a5,31(sp)

80008c10 <.L34>:
80008c10:	01f14703          	lbu	a4,31(sp)
80008c14:	00914783          	lbu	a5,9(sp)
80008c18:	fcf766e3          	bltu	a4,a5,80008be4 <.L35>
    }
    pwmv2_config_pwm(pwm_x, chn, &pwm_pair_config->pwm[0], true);
80008c1c:	4712                	lw	a4,4(sp)
80008c1e:	00b14783          	lbu	a5,11(sp)
80008c22:	4685                	li	a3,1
80008c24:	863a                	mv	a2,a4
80008c26:	85be                	mv	a1,a5
80008c28:	4532                	lw	a0,12(sp)
80008c2a:	9a7fc0ef          	jal	800055d0 <pwmv2_config_pwm>
    pwmv2_config_pwm(pwm_x, chn + 1, &pwm_pair_config->pwm[1], true);
80008c2e:	00b14783          	lbu	a5,11(sp)
80008c32:	0785                	addi	a5,a5,1
80008c34:	0ff7f713          	zext.b	a4,a5
80008c38:	4792                	lw	a5,4(sp)
80008c3a:	07f1                	addi	a5,a5,28
80008c3c:	4685                	li	a3,1
80008c3e:	863e                	mv	a2,a5
80008c40:	85ba                	mv	a1,a4
80008c42:	4532                	lw	a0,12(sp)
80008c44:	98dfc0ef          	jal	800055d0 <pwmv2_config_pwm>

    return status_success;
80008c48:	4781                	li	a5,0
}
80008c4a:	853e                	mv	a0,a5
80008c4c:	50b2                	lw	ra,44(sp)
80008c4e:	6145                	addi	sp,sp,48
80008c50:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_freq_in_hz:

80008c52 <pllctlv2_get_pll_freq_in_hz>:
        }
    }
}

uint32_t pllctlv2_get_pll_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll)
{
80008c52:	7139                	addi	sp,sp,-64
80008c54:	de06                	sw	ra,60(sp)
80008c56:	c62a                	sw	a0,12(sp)
80008c58:	87ae                	mv	a5,a1
80008c5a:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80008c5e:	d602                	sw	zero,44(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008c60:	47b2                	lw	a5,12(sp)
80008c62:	12078963          	beqz	a5,80008d94 <.L34>
80008c66:	00b14703          	lbu	a4,11(sp)
80008c6a:	4789                	li	a5,2
80008c6c:	12e7e463          	bltu	a5,a4,80008d94 <.L34>

80008c70 <.LBB3>:
        uint32_t mfi = PLLCTLV2_PLL_MFI_MFI_GET(ptr->PLL[pll].MFI);
80008c70:	00b14783          	lbu	a5,11(sp)
80008c74:	4732                	lw	a4,12(sp)
80008c76:	0785                	addi	a5,a5,1
80008c78:	079e                	slli	a5,a5,0x7
80008c7a:	97ba                	add	a5,a5,a4
80008c7c:	439c                	lw	a5,0(a5)
80008c7e:	07f7f793          	andi	a5,a5,127
80008c82:	d23e                	sw	a5,36(sp)
        uint32_t mfn = PLLCTLV2_PLL_MFN_MFN_GET(ptr->PLL[pll].MFN);
80008c84:	00b14783          	lbu	a5,11(sp)
80008c88:	4732                	lw	a4,12(sp)
80008c8a:	0785                	addi	a5,a5,1
80008c8c:	079e                	slli	a5,a5,0x7
80008c8e:	97ba                	add	a5,a5,a4
80008c90:	43d8                	lw	a4,4(a5)
80008c92:	400007b7          	lui	a5,0x40000
80008c96:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008c98:	8ff9                	and	a5,a5,a4
80008c9a:	d03e                	sw	a5,32(sp)
        uint32_t mfd = PLLCTLV2_PLL_MFD_MFD_GET(ptr->PLL[pll].MFD);
80008c9c:	00b14783          	lbu	a5,11(sp)
80008ca0:	4732                	lw	a4,12(sp)
80008ca2:	0785                	addi	a5,a5,1
80008ca4:	079e                	slli	a5,a5,0x7
80008ca6:	97ba                	add	a5,a5,a4
80008ca8:	4798                	lw	a4,8(a5)
80008caa:	400007b7          	lui	a5,0x40000
80008cae:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008cb0:	8ff9                	and	a5,a5,a4
80008cb2:	ce3e                	sw	a5,28(sp)
        /* Trade-off for avoiding the float computing.
         * Ensure both `mfd` and `PLLCTLV2_PLL_XTAL_FREQ` are n * `FREQ_1MHz`, n is a positive integer
         */
        assert((mfd / FREQ_1MHz) * FREQ_1MHz == mfd);
80008cb4:	4772                	lw	a4,28(sp)
80008cb6:	431be7b7          	lui	a5,0x431be
80008cba:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008cbe:	02f737b3          	mulhu	a5,a4,a5
80008cc2:	83c9                	srli	a5,a5,0x12
80008cc4:	000f46b7          	lui	a3,0xf4
80008cc8:	24068693          	addi	a3,a3,576 # f4240 <__AXI_SRAM_segment_size__+0x74240>
80008ccc:	02d787b3          	mul	a5,a5,a3
80008cd0:	40f707b3          	sub	a5,a4,a5
80008cd4:	cb89                	beqz	a5,80008ce6 <.L35>
80008cd6:	06f00613          	li	a2,111
80008cda:	1f418593          	addi	a1,gp,500 # 80003a8c <.LC0>
80008cde:	23418513          	addi	a0,gp,564 # 80003acc <.LC1>
80008ce2:	e4dfc0ef          	jal	80005b2e <__SEGGER_RTL_X_assert>

80008ce6 <.L35>:
        assert((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * FREQ_1MHz == PLLCTLV2_PLL_XTAL_FREQ);

        uint32_t scaled_num;
        uint32_t scaled_denom;
        uint32_t shifted_mfn;
        uint32_t max_mfn = 0xFFFFFFFF / (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz);
80008ce6:	0aaab7b7          	lui	a5,0xaaab
80008cea:	aaa78793          	addi	a5,a5,-1366 # aaaaaaa <_extram_size+0x8aaaaaa>
80008cee:	cc3e                	sw	a5,24(sp)
        if (mfn < max_mfn) {
80008cf0:	5702                	lw	a4,32(sp)
80008cf2:	47e2                	lw	a5,24(sp)
80008cf4:	02f77f63          	bgeu	a4,a5,80008d32 <.L36>
            scaled_num =  (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * mfn;
80008cf8:	5702                	lw	a4,32(sp)
80008cfa:	87ba                	mv	a5,a4
80008cfc:	0786                	slli	a5,a5,0x1
80008cfe:	97ba                	add	a5,a5,a4
80008d00:	078e                	slli	a5,a5,0x3
80008d02:	c83e                	sw	a5,16(sp)
            scaled_denom = mfd / FREQ_1MHz;
80008d04:	4772                	lw	a4,28(sp)
80008d06:	431be7b7          	lui	a5,0x431be
80008d0a:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008d0e:	02f737b3          	mulhu	a5,a4,a5
80008d12:	83c9                	srli	a5,a5,0x12
80008d14:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + scaled_num / scaled_denom;
80008d16:	5712                	lw	a4,36(sp)
80008d18:	016e37b7          	lui	a5,0x16e3
80008d1c:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008d20:	02f70733          	mul	a4,a4,a5
80008d24:	46c2                	lw	a3,16(sp)
80008d26:	47d2                	lw	a5,20(sp)
80008d28:	02f6d7b3          	divu	a5,a3,a5
80008d2c:	97ba                	add	a5,a5,a4
80008d2e:	d63e                	sw	a5,44(sp)
80008d30:	a095                	j	80008d94 <.L34>

80008d32 <.L36>:
        } else {
            shifted_mfn = mfn;
80008d32:	5782                	lw	a5,32(sp)
80008d34:	d43e                	sw	a5,40(sp)
            while (shifted_mfn > max_mfn) {
80008d36:	a021                	j	80008d3e <.L37>

80008d38 <.L38>:
                shifted_mfn >>= 1;
80008d38:	57a2                	lw	a5,40(sp)
80008d3a:	8385                	srli	a5,a5,0x1
80008d3c:	d43e                	sw	a5,40(sp)

80008d3e <.L37>:
            while (shifted_mfn > max_mfn) {
80008d3e:	5722                	lw	a4,40(sp)
80008d40:	47e2                	lw	a5,24(sp)
80008d42:	fee7ebe3          	bltu	a5,a4,80008d38 <.L38>
            }
            scaled_denom = mfd / FREQ_1MHz;
80008d46:	4772                	lw	a4,28(sp)
80008d48:	431be7b7          	lui	a5,0x431be
80008d4c:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008d50:	02f737b3          	mulhu	a5,a4,a5
80008d54:	83c9                	srli	a5,a5,0x12
80008d56:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * shifted_mfn) / scaled_denom +  ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * (mfn - shifted_mfn)) / scaled_denom;
80008d58:	5712                	lw	a4,36(sp)
80008d5a:	016e37b7          	lui	a5,0x16e3
80008d5e:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008d62:	02f706b3          	mul	a3,a4,a5
80008d66:	5722                	lw	a4,40(sp)
80008d68:	87ba                	mv	a5,a4
80008d6a:	0786                	slli	a5,a5,0x1
80008d6c:	97ba                	add	a5,a5,a4
80008d6e:	078e                	slli	a5,a5,0x3
80008d70:	873e                	mv	a4,a5
80008d72:	47d2                	lw	a5,20(sp)
80008d74:	02f757b3          	divu	a5,a4,a5
80008d78:	96be                	add	a3,a3,a5
80008d7a:	5702                	lw	a4,32(sp)
80008d7c:	57a2                	lw	a5,40(sp)
80008d7e:	8f1d                	sub	a4,a4,a5
80008d80:	87ba                	mv	a5,a4
80008d82:	0786                	slli	a5,a5,0x1
80008d84:	97ba                	add	a5,a5,a4
80008d86:	078e                	slli	a5,a5,0x3
80008d88:	873e                	mv	a4,a5
80008d8a:	47d2                	lw	a5,20(sp)
80008d8c:	02f757b3          	divu	a5,a4,a5
80008d90:	97b6                	add	a5,a5,a3
80008d92:	d63e                	sw	a5,44(sp)

80008d94 <.L34>:
        }
    }
    return freq;
80008d94:	57b2                	lw	a5,44(sp)
}
80008d96:	853e                	mv	a0,a5
80008d98:	50f2                	lw	ra,60(sp)
80008d9a:	6121                	addi	sp,sp,64
80008d9c:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_postdiv_freq_in_hz:

80008d9e <pllctlv2_get_pll_postdiv_freq_in_hz>:

uint32_t pllctlv2_get_pll_postdiv_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll, pllctlv2_clk_t clk)
{
80008d9e:	7179                	addi	sp,sp,-48
80008da0:	d606                	sw	ra,44(sp)
80008da2:	c62a                	sw	a0,12(sp)
80008da4:	87ae                	mv	a5,a1
80008da6:	8732                	mv	a4,a2
80008da8:	00f105a3          	sb	a5,11(sp)
80008dac:	87ba                	mv	a5,a4
80008dae:	00f10523          	sb	a5,10(sp)
    uint32_t postdiv_freq = 0;
80008db2:	ce02                	sw	zero,28(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008db4:	47b2                	lw	a5,12(sp)
80008db6:	cba5                	beqz	a5,80008e26 <.L41>
80008db8:	00b14703          	lbu	a4,11(sp)
80008dbc:	4789                	li	a5,2
80008dbe:	06e7e463          	bltu	a5,a4,80008e26 <.L41>

80008dc2 <.LBB4>:
        uint32_t postdiv = PLLCTLV2_PLL_DIV_DIV_GET(ptr->PLL[pll].DIV[clk]);
80008dc2:	00b14683          	lbu	a3,11(sp)
80008dc6:	00a14783          	lbu	a5,10(sp)
80008dca:	4732                	lw	a4,12(sp)
80008dcc:	0696                	slli	a3,a3,0x5
80008dce:	97b6                	add	a5,a5,a3
80008dd0:	03078793          	addi	a5,a5,48
80008dd4:	078a                	slli	a5,a5,0x2
80008dd6:	97ba                	add	a5,a5,a4
80008dd8:	439c                	lw	a5,0(a5)
80008dda:	03f7f793          	andi	a5,a5,63
80008dde:	cc3e                	sw	a5,24(sp)
        uint32_t pll_freq = pllctlv2_get_pll_freq_in_hz(ptr, pll);
80008de0:	00b14783          	lbu	a5,11(sp)
80008de4:	85be                	mv	a1,a5
80008de6:	4532                	lw	a0,12(sp)
80008de8:	35ad                	jal	80008c52 <pllctlv2_get_pll_freq_in_hz>
80008dea:	ca2a                	sw	a0,20(sp)
        postdiv_freq = (uint32_t) (pll_freq / (100 + postdiv * 100 / 5U) * 100);
80008dec:	4762                	lw	a4,24(sp)
80008dee:	87ba                	mv	a5,a4
80008df0:	078a                	slli	a5,a5,0x2
80008df2:	97ba                	add	a5,a5,a4
80008df4:	00279713          	slli	a4,a5,0x2
80008df8:	97ba                	add	a5,a5,a4
80008dfa:	078a                	slli	a5,a5,0x2
80008dfc:	873e                	mv	a4,a5
80008dfe:	ccccd7b7          	lui	a5,0xccccd
80008e02:	ccd78793          	addi	a5,a5,-819 # cccccccd <__FLASH_segment_end__+0x4bcccccd>
80008e06:	02f737b3          	mulhu	a5,a4,a5
80008e0a:	8389                	srli	a5,a5,0x2
80008e0c:	06478793          	addi	a5,a5,100
80008e10:	4752                	lw	a4,20(sp)
80008e12:	02f75733          	divu	a4,a4,a5
80008e16:	87ba                	mv	a5,a4
80008e18:	078a                	slli	a5,a5,0x2
80008e1a:	97ba                	add	a5,a5,a4
80008e1c:	00279713          	slli	a4,a5,0x2
80008e20:	97ba                	add	a5,a5,a4
80008e22:	078a                	slli	a5,a5,0x2
80008e24:	ce3e                	sw	a5,28(sp)

80008e26 <.L41>:
    }

    return postdiv_freq;
80008e26:	47f2                	lw	a5,28(sp)
}
80008e28:	853e                	mv	a0,a5
80008e2a:	50b2                	lw	ra,44(sp)
80008e2c:	6145                	addi	sp,sp,48
80008e2e:	8082                	ret

Disassembly of section .text.adc16_get_channel_default_config:

80008e30 <adc16_get_channel_default_config>:

void adc16_get_channel_default_config(adc16_channel_config_t *config)
{
80008e30:	1141                	addi	sp,sp,-16
80008e32:	c62a                	sw	a0,12(sp)
    config->ch                 = 0;
80008e34:	47b2                	lw	a5,12(sp)
80008e36:	00078023          	sb	zero,0(a5)
    config->sample_cycle       = 10;
80008e3a:	47b2                	lw	a5,12(sp)
80008e3c:	4729                	li	a4,10
80008e3e:	c798                	sw	a4,8(a5)
    config->sample_cycle_shift = 0;
80008e40:	47b2                	lw	a5,12(sp)
80008e42:	000783a3          	sb	zero,7(a5)
    config->thshdh             = 0xffff;
80008e46:	47b2                	lw	a5,12(sp)
80008e48:	577d                	li	a4,-1
80008e4a:	00e79123          	sh	a4,2(a5)
    config->thshdl             = 0x0000;
80008e4e:	47b2                	lw	a5,12(sp)
80008e50:	00079223          	sh	zero,4(a5)
    config->wdog_int_en        = false;
80008e54:	47b2                	lw	a5,12(sp)
80008e56:	00078323          	sb	zero,6(a5)
}
80008e5a:	0001                	nop
80008e5c:	0141                	addi	sp,sp,16
80008e5e:	8082                	ret

Disassembly of section .text.adc16_do_calibration:

80008e60 <adc16_do_calibration>:

static hpm_stat_t adc16_do_calibration(ADC16_Type *ptr)
{
80008e60:	7155                	addi	sp,sp,-208
80008e62:	c786                	sw	ra,204(sp)
80008e64:	c62a                	sw	a0,12(sp)
    uint64_t param64;
    uint32_t param32;
    uint32_t temp;

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
80008e66:	4532                	lw	a0,12(sp)
80008e68:	6585                	lui	a1,0x1
80008e6a:	95aa                	add	a1,a1,a0
80008e6c:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008e70:	89bd                	andi	a1,a1,15
80008e72:	db2e                	sw	a1,180(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008e74:	4532                	lw	a0,12(sp)
80008e76:	6585                	lui	a1,0x1
80008e78:	95aa                	add	a1,a1,a0
80008e7a:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008e7e:	99c1                	andi	a1,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008e80:	0015e513          	ori	a0,a1,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008e84:	4332                	lw	t1,12(sp)
80008e86:	6585                	lui	a1,0x1
80008e88:	959a                	add	a1,a1,t1
80008e8a:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008e8e:	4532                	lw	a0,12(sp)
80008e90:	6585                	lui	a1,0x1
80008e92:	95aa                	add	a1,a1,a0
80008e94:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008e98:	6585                	lui	a1,0x1
80008e9a:	8d4d                	or	a0,a0,a1
80008e9c:	4332                	lw	t1,12(sp)
80008e9e:	6585                	lui	a1,0x1
80008ea0:	959a                	add	a1,a1,t1
80008ea2:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008ea6:	df02                	sw	zero,188(sp)
80008ea8:	a811                	j	80008ebc <.L4>

80008eaa <.L5>:
        adc16_params[i] = 0;
80008eaa:	557a                	lw	a0,188(sp)
80008eac:	080c                	addi	a1,sp,16
80008eae:	050a                	slli	a0,a0,0x2
80008eb0:	95aa                	add	a1,a1,a0
80008eb2:	0005a023          	sw	zero,0(a1)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008eb6:	55fa                	lw	a1,188(sp)
80008eb8:	0585                	addi	a1,a1,1
80008eba:	df2e                	sw	a1,188(sp)

80008ebc <.L4>:
80008ebc:	557a                	lw	a0,188(sp)
80008ebe:	02100593          	li	a1,33
80008ec2:	fea5f4e3          	bgeu	a1,a0,80008eaa <.L5>
    }

    /* Enable reg_en */
    /* Enable bandgap_en */
    ptr->ADC16_CONFIG0 |= ADC16_ADC16_CONFIG0_REG_EN_MASK
80008ec6:	4532                	lw	a0,12(sp)
80008ec8:	6585                	lui	a1,0x1
80008eca:	95aa                	add	a1,a1,a0
80008ecc:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008ed0:	018005b7          	lui	a1,0x1800
80008ed4:	8d4d                	or	a0,a0,a1
80008ed6:	4332                	lw	t1,12(sp)
80008ed8:	6585                	lui	a1,0x1
80008eda:	959a                	add	a1,a1,t1
80008edc:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
                       |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK;

    /* Set cal_avg_cfg for 32 loops */
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
80008ee0:	4532                	lw	a0,12(sp)
80008ee2:	6585                	lui	a1,0x1
80008ee4:	95aa                	add	a1,a1,a0
80008ee6:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008eea:	ff9005b7          	lui	a1,0xff900
80008eee:	15fd                	addi	a1,a1,-1 # ff8fffff <__AHB_SRAM_segment_end__+0xf6f7fff>
80008ef0:	8d6d                	and	a0,a0,a1
                       | ADC16_ADC16_CONFIG0_CAL_AVG_CFG_SET(5);
80008ef2:	005005b7          	lui	a1,0x500
80008ef6:	8d4d                	or	a0,a0,a1
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
80008ef8:	4332                	lw	t1,12(sp)
80008efa:	6585                	lui	a1,0x1
80008efc:	959a                	add	a1,a1,t1
80008efe:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Enable ahb_en */
    ptr->ADC_CFG0 |= ADC16_ADC_CFG0_ADC_AHB_EN_MASK | (1 << 2);
80008f02:	4532                	lw	a0,12(sp)
80008f04:	6585                	lui	a1,0x1
80008f06:	95aa                	add	a1,a1,a0
80008f08:	1085a503          	lw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>
80008f0c:	200005b7          	lui	a1,0x20000
80008f10:	0591                	addi	a1,a1,4 # 20000004 <_extram_size+0x1e000004>
80008f12:	8d4d                	or	a0,a0,a1
80008f14:	4332                	lw	t1,12(sp)
80008f16:	6585                	lui	a1,0x1
80008f18:	959a                	add	a1,a1,t1
80008f1a:	10a5a423          	sw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008f1e:	4532                	lw	a0,12(sp)
80008f20:	6585                	lui	a1,0x1
80008f22:	95aa                	add	a1,a1,a0
80008f24:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008f28:	75fd                	lui	a1,0xfffff
80008f2a:	15fd                	addi	a1,a1,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008f2c:	8d6d                	and	a0,a0,a1
80008f2e:	4332                	lw	t1,12(sp)
80008f30:	6585                	lui	a1,0x1
80008f32:	959a                	add	a1,a1,t1
80008f34:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008f38:	4532                	lw	a0,12(sp)
80008f3a:	6585                	lui	a1,0x1
80008f3c:	95aa                	add	a1,a1,a0
80008f3e:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008f42:	ff05f513          	andi	a0,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008f46:	55da                	lw	a1,180(sp)
80008f48:	89bd                	andi	a1,a1,15
80008f4a:	8d4d                	or	a0,a0,a1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008f4c:	4332                	lw	t1,12(sp)
80008f4e:	6585                	lui	a1,0x1
80008f50:	959a                	add	a1,a1,t1
80008f52:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    for (j = 0; j < 4; j++) {
80008f56:	dd02                	sw	zero,184(sp)
80008f58:	a841                	j	80008fe8 <.L6>

80008f5a <.L10>:
        /* Set startcal */
        ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_STARTCAL_MASK;
80008f5a:	4532                	lw	a0,12(sp)
80008f5c:	6585                	lui	a1,0x1
80008f5e:	95aa                	add	a1,a1,a0
80008f60:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008f64:	0045e513          	ori	a0,a1,4
80008f68:	4332                	lw	t1,12(sp)
80008f6a:	6585                	lui	a1,0x1
80008f6c:	959a                	add	a1,a1,t1
80008f6e:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Clear startcal */
        ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_STARTCAL_MASK;
80008f72:	4532                	lw	a0,12(sp)
80008f74:	6585                	lui	a1,0x1
80008f76:	95aa                	add	a1,a1,a0
80008f78:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008f7c:	ffb5f513          	andi	a0,a1,-5
80008f80:	4332                	lw	t1,12(sp)
80008f82:	6585                	lui	a1,0x1
80008f84:	959a                	add	a1,a1,t1
80008f86:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Polling calibration status */
        while (ADC16_ANA_STATUS_CALON_GET(ptr->ANA_STATUS)) {
80008f8a:	0001                	nop

80008f8c <.L7>:
80008f8c:	4532                	lw	a0,12(sp)
80008f8e:	6585                	lui	a1,0x1
80008f90:	95aa                	add	a1,a1,a0
80008f92:	2105a583          	lw	a1,528(a1) # 1210 <__NOR_CFG_OPTION_segment_size__+0x610>
80008f96:	0805f593          	andi	a1,a1,128
80008f9a:	f9ed                	bnez	a1,80008f8c <.L7>
        }

        /* Read parameters */
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008f9c:	df02                	sw	zero,188(sp)
80008f9e:	a82d                	j	80008fd8 <.L8>

80008fa0 <.L9>:
            adc16_params[i] += ADC16_ADC16_PARAMS_PARAM_VAL_GET(ptr->ADC16_PARAMS[i]);
80008fa0:	4532                	lw	a0,12(sp)
80008fa2:	537a                	lw	t1,188(sp)
80008fa4:	6585                	lui	a1,0x1
80008fa6:	a0058593          	addi	a1,a1,-1536 # a00 <__ILM_segment_used_end__+0x1ca>
80008faa:	959a                	add	a1,a1,t1
80008fac:	0586                	slli	a1,a1,0x1
80008fae:	95aa                	add	a1,a1,a0
80008fb0:	0005d583          	lhu	a1,0(a1)
80008fb4:	0805c5b3          	zext.h	a1,a1
80008fb8:	832e                	mv	t1,a1
80008fba:	557a                	lw	a0,188(sp)
80008fbc:	080c                	addi	a1,sp,16
80008fbe:	050a                	slli	a0,a0,0x2
80008fc0:	95aa                	add	a1,a1,a0
80008fc2:	418c                	lw	a1,0(a1)
80008fc4:	00b30533          	add	a0,t1,a1
80008fc8:	537a                	lw	t1,188(sp)
80008fca:	080c                	addi	a1,sp,16
80008fcc:	030a                	slli	t1,t1,0x2
80008fce:	959a                	add	a1,a1,t1
80008fd0:	c188                	sw	a0,0(a1)
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008fd2:	55fa                	lw	a1,188(sp)
80008fd4:	0585                	addi	a1,a1,1
80008fd6:	df2e                	sw	a1,188(sp)

80008fd8 <.L8>:
80008fd8:	557a                	lw	a0,188(sp)
80008fda:	02100593          	li	a1,33
80008fde:	fca5f1e3          	bgeu	a1,a0,80008fa0 <.L9>
    for (j = 0; j < 4; j++) {
80008fe2:	55ea                	lw	a1,184(sp)
80008fe4:	0585                	addi	a1,a1,1
80008fe6:	dd2e                	sw	a1,184(sp)

80008fe8 <.L6>:
80008fe8:	556a                	lw	a0,184(sp)
80008fea:	458d                	li	a1,3
80008fec:	f6a5f7e3          	bgeu	a1,a0,80008f5a <.L10>
        }
    }

    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] -= 0x800;
80008ff0:	45da                	lw	a1,148(sp)
80008ff2:	80058593          	addi	a1,a1,-2048
80008ff6:	cb2e                	sw	a1,148(sp)
    param01 = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] - adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
80008ff8:	454a                	lw	a0,144(sp)
80008ffa:	45da                	lw	a1,148(sp)
80008ffc:	40b505b3          	sub	a1,a0,a1
80009000:	d92e                	sw	a1,176(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
80009002:	4542                	lw	a0,16(sp)
                                                    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
80009004:	45da                	lw	a1,148(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
80009006:	40b505b3          	sub	a1,a0,a1
8000900a:	c92e                	sw	a1,144(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] = 0;
8000900c:	c802                	sw	zero,16(sp)

    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
8000900e:	4585                	li	a1,1
80009010:	df2e                	sw	a1,188(sp)
80009012:	a815                	j	80009046 <.L11>

80009014 <.L12>:
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80009014:	454a                	lw	a0,144(sp)
80009016:	537a                	lw	t1,188(sp)
80009018:	080c                	addi	a1,sp,16
8000901a:	030a                	slli	t1,t1,0x2
8000901c:	959a                	add	a1,a1,t1
8000901e:	418c                	lw	a1,0(a1)
80009020:	952e                	add	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
80009022:	45da                	lw	a1,148(sp)
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80009024:	8d0d                	sub	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
80009026:	55fa                	lw	a1,188(sp)
80009028:	fff58313          	addi	t1,a1,-1
8000902c:	080c                	addi	a1,sp,16
8000902e:	030a                	slli	t1,t1,0x2
80009030:	959a                	add	a1,a1,t1
80009032:	418c                	lw	a1,0(a1)
80009034:	952e                	add	a0,a0,a1
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80009036:	537a                	lw	t1,188(sp)
80009038:	080c                	addi	a1,sp,16
8000903a:	030a                	slli	t1,t1,0x2
8000903c:	959a                	add	a1,a1,t1
8000903e:	c188                	sw	a0,0(a1)
    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
80009040:	55fa                	lw	a1,188(sp)
80009042:	0585                	addi	a1,a1,1
80009044:	df2e                	sw	a1,188(sp)

80009046 <.L11>:
80009046:	557a                	lw	a0,188(sp)
80009048:	45fd                	li	a1,31
8000904a:	fca5f5e3          	bgeu	a1,a0,80009014 <.L12>
    }

    param02 = (param01 + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA31] + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32]) >> 6;
8000904e:	453a                	lw	a0,140(sp)
80009050:	55ca                	lw	a1,176(sp)
80009052:	952e                	add	a0,a0,a1
80009054:	45ca                	lw	a1,144(sp)
80009056:	95aa                	add	a1,a1,a0
80009058:	8199                	srli	a1,a1,0x6
8000905a:	d72e                	sw	a1,172(sp)
    param64 = 0x10000ll * param02;
8000905c:	55ba                	lw	a1,172(sp)
8000905e:	862e                	mv	a2,a1
80009060:	4681                	li	a3,0
80009062:	01065593          	srli	a1,a2,0x10
80009066:	01069793          	slli	a5,a3,0x10
8000906a:	8fcd                	or	a5,a5,a1
8000906c:	01061713          	slli	a4,a2,0x10
80009070:	d13a                	sw	a4,160(sp)
80009072:	d33e                	sw	a5,164(sp)
    param64 = param64 / (0x20000 - param02 / 2);
80009074:	57ba                	lw	a5,172(sp)
80009076:	8385                	srli	a5,a5,0x1
80009078:	00020737          	lui	a4,0x20
8000907c:	40f707b3          	sub	a5,a4,a5
80009080:	883e                	mv	a6,a5
80009082:	4881                	li	a7,0
80009084:	8642                	mv	a2,a6
80009086:	86c6                	mv	a3,a7
80009088:	550a                	lw	a0,160(sp)
8000908a:	559a                	lw	a1,164(sp)
8000908c:	1cf000ef          	jal	80009a5a <__udivdi3>
80009090:	872a                	mv	a4,a0
80009092:	87ae                	mv	a5,a1
80009094:	d13a                	sw	a4,160(sp)
80009096:	d33e                	sw	a5,164(sp)
    param32 = (uint32_t)param64;
80009098:	578a                	lw	a5,160(sp)
8000909a:	cf3e                	sw	a5,156(sp)

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
8000909c:	df02                	sw	zero,188(sp)
8000909e:	a005                	j	800090be <.L13>

800090a0 <.L14>:
        adc16_params[i] >>= 6;
800090a0:	577a                	lw	a4,188(sp)
800090a2:	081c                	addi	a5,sp,16
800090a4:	070a                	slli	a4,a4,0x2
800090a6:	97ba                	add	a5,a5,a4
800090a8:	439c                	lw	a5,0(a5)
800090aa:	0067d713          	srli	a4,a5,0x6
800090ae:	56fa                	lw	a3,188(sp)
800090b0:	081c                	addi	a5,sp,16
800090b2:	068a                	slli	a3,a3,0x2
800090b4:	97b6                	add	a5,a5,a3
800090b6:	c398                	sw	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
800090b8:	57fa                	lw	a5,188(sp)
800090ba:	0785                	addi	a5,a5,1
800090bc:	df3e                	sw	a5,188(sp)

800090be <.L13>:
800090be:	577a                	lw	a4,188(sp)
800090c0:	02100793          	li	a5,33
800090c4:	fce7fee3          	bgeu	a5,a4,800090a0 <.L14>
    }

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800090c8:	4732                	lw	a4,12(sp)
800090ca:	6785                	lui	a5,0x1
800090cc:	97ba                	add	a5,a5,a4
800090ce:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800090d2:	6785                	lui	a5,0x1
800090d4:	8f5d                	or	a4,a4,a5
800090d6:	46b2                	lw	a3,12(sp)
800090d8:	6785                	lui	a5,0x1
800090da:	97b6                	add	a5,a5,a3
800090dc:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800090e0:	4732                	lw	a4,12(sp)
800090e2:	6785                	lui	a5,0x1
800090e4:	97ba                	add	a5,a5,a4
800090e6:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800090ea:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
800090ec:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800090f0:	46b2                	lw	a3,12(sp)
800090f2:	6785                	lui	a5,0x1
800090f4:	97b6                	add	a5,a5,a3
800090f6:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Write parameters */
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
800090fa:	df02                	sw	zero,188(sp)
800090fc:	a02d                	j	80009126 <.L15>

800090fe <.L16>:
        ptr->ADC16_PARAMS[i] = (uint16_t)(adc16_params[i]);
800090fe:	577a                	lw	a4,188(sp)
80009100:	081c                	addi	a5,sp,16
80009102:	070a                	slli	a4,a4,0x2
80009104:	97ba                	add	a5,a5,a4
80009106:	439c                	lw	a5,0(a5)
80009108:	0807c733          	zext.h	a4,a5
8000910c:	46b2                	lw	a3,12(sp)
8000910e:	567a                	lw	a2,188(sp)
80009110:	6785                	lui	a5,0x1
80009112:	a0078793          	addi	a5,a5,-1536 # a00 <__ILM_segment_used_end__+0x1ca>
80009116:	97b2                	add	a5,a5,a2
80009118:	0786                	slli	a5,a5,0x1
8000911a:	97b6                	add	a5,a5,a3
8000911c:	00e79023          	sh	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
80009120:	57fa                	lw	a5,188(sp)
80009122:	0785                	addi	a5,a5,1
80009124:	df3e                	sw	a5,188(sp)

80009126 <.L15>:
80009126:	577a                	lw	a4,188(sp)
80009128:	02100793          	li	a5,33
8000912c:	fce7f9e3          	bgeu	a5,a4,800090fe <.L16>
    }

    /* Set ADC16 Config0 */
    temp = ptr->ADC16_CONFIG0;
80009130:	4732                	lw	a4,12(sp)
80009132:	6785                	lui	a5,0x1
80009134:	97ba                	add	a5,a5,a4
80009136:	4447a783          	lw	a5,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
8000913a:	cd3e                	sw	a5,152(sp)

    temp &= ~(ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK | ADC16_ADC16_CONFIG0_CONV_PARAM_MASK);
8000913c:	476a                	lw	a4,152(sp)
8000913e:	ff8fc7b7          	lui	a5,0xff8fc
80009142:	8ff9                	and	a5,a5,a4
80009144:	cd3e                	sw	a5,152(sp)

    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
         |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK
         |  ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK
         |  ADC16_ADC16_CONFIG0_CONV_PARAM_SET(param32);
80009146:	477a                	lw	a4,156(sp)
80009148:	6791                	lui	a5,0x4
8000914a:	17fd                	addi	a5,a5,-1 # 3fff <__BOOT_HEADER_segment_size__+0x1fff>
8000914c:	8f7d                	and	a4,a4,a5
    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
8000914e:	47ea                	lw	a5,152(sp)
80009150:	8f5d                	or	a4,a4,a5
80009152:	01f007b7          	lui	a5,0x1f00
80009156:	8fd9                	or	a5,a5,a4
80009158:	cd3e                	sw	a5,152(sp)

    ptr->ADC16_CONFIG0 = temp;
8000915a:	4732                	lw	a4,12(sp)
8000915c:	6785                	lui	a5,0x1
8000915e:	97ba                	add	a5,a5,a4
80009160:	476a                	lw	a4,152(sp)
80009162:	44e7a223          	sw	a4,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80009166:	4732                	lw	a4,12(sp)
80009168:	6785                	lui	a5,0x1
8000916a:	97ba                	add	a5,a5,a4
8000916c:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80009170:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80009174:	57da                	lw	a5,180(sp)
80009176:	8bbd                	andi	a5,a5,15
80009178:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000917a:	46b2                	lw	a3,12(sp)
8000917c:	6785                	lui	a5,0x1
8000917e:	97b6                	add	a5,a5,a3
80009180:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80009184:	4732                	lw	a4,12(sp)
80009186:	6785                	lui	a5,0x1
80009188:	97ba                	add	a5,a5,a4
8000918a:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000918e:	77fd                	lui	a5,0xfffff
80009190:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80009192:	8f7d                	and	a4,a4,a5
80009194:	46b2                	lw	a3,12(sp)
80009196:	6785                	lui	a5,0x1
80009198:	97b6                	add	a5,a5,a3
8000919a:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    return status_success;
8000919e:	4781                	li	a5,0
}
800091a0:	853e                	mv	a0,a5
800091a2:	40be                	lw	ra,204(sp)
800091a4:	6169                	addi	sp,sp,208
800091a6:	8082                	ret

Disassembly of section .text.adc16_init:

800091a8 <adc16_init>:

    return status_success;
}

hpm_stat_t adc16_init(ADC16_Type *ptr, adc16_config_t *config)
{
800091a8:	7179                	addi	sp,sp,-48
800091aa:	d606                	sw	ra,44(sp)
800091ac:	c62a                	sw	a0,12(sp)
800091ae:	c42e                	sw	a1,8(sp)
    uint32_t clk_div_temp;

    /* Set convert clock number and clock period */
    if (config->adc_clk_div - 1 > ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)  {
800091b0:	47a2                	lw	a5,8(sp)
800091b2:	43dc                	lw	a5,4(a5)
800091b4:	fff78713          	addi	a4,a5,-1
800091b8:	47bd                	li	a5,15
800091ba:	00e7f463          	bgeu	a5,a4,800091c2 <.L21>
        return status_invalid_argument;
800091be:	4789                	li	a5,2
800091c0:	a21d                	j	800092e6 <.L22>

800091c2 <.L21>:
    }

    /* Set ADC minimum conversion cycle and ADC clock divider */
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
800091c2:	47a2                	lw	a5,8(sp)
800091c4:	0007c783          	lbu	a5,0(a5)
800091c8:	0792                	slli	a5,a5,0x4
800091ca:	1f07f713          	andi	a4,a5,496
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(config->adc_clk_div - 1);
800091ce:	47a2                	lw	a5,8(sp)
800091d0:	43dc                	lw	a5,4(a5)
800091d2:	17fd                	addi	a5,a5,-1
800091d4:	8bbd                	andi	a5,a5,15
800091d6:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
800091d8:	46b2                	lw	a3,12(sp)
800091da:	6785                	lui	a5,0x1
800091dc:	97b6                	add	a5,a5,a3
800091de:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Set ahb_en */
    /* Set the duration of the conversion */
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
800091e2:	47a2                	lw	a5,8(sp)
800091e4:	00a7c783          	lbu	a5,10(a5)
800091e8:	01f79713          	slli	a4,a5,0x1f
                  | ADC16_ADC_CFG0_ADC_AHB_EN_SET(config->adc_ahb_en)
800091ec:	47a2                	lw	a5,8(sp)
800091ee:	00b7c783          	lbu	a5,11(a5)
800091f2:	01d79693          	slli	a3,a5,0x1d
800091f6:	200007b7          	lui	a5,0x20000
800091fa:	8ff5                	and	a5,a5,a3
800091fc:	8fd9                	or	a5,a5,a4
                  | ADC16_ADC_CFG0_PORT3_REALTIME_SET(config->port3_realtime);
800091fe:	4722                	lw	a4,8(sp)
80009200:	00874703          	lbu	a4,8(a4) # 20008 <__FLASH_segment_used_size__+0x18000>
80009204:	8f5d                	or	a4,a4,a5
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
80009206:	46b2                	lw	a3,12(sp)
80009208:	6785                	lui	a5,0x1
8000920a:	97b6                	add	a5,a5,a3
8000920c:	10e7a423          	sw	a4,264(a5) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Set wait_dis */
    ptr->BUF_CFG0 = ADC16_BUF_CFG0_WAIT_DIS_SET(config->wait_dis);
80009210:	47a2                	lw	a5,8(sp)
80009212:	0097c783          	lbu	a5,9(a5)
80009216:	873e                	mv	a4,a5
80009218:	47b2                	lw	a5,12(sp)
8000921a:	50e7a023          	sw	a4,1280(a5)

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
8000921e:	4732                	lw	a4,12(sp)
80009220:	6785                	lui	a5,0x1
80009222:	97ba                	add	a5,a5,a4
80009224:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80009228:	8bbd                	andi	a5,a5,15
8000922a:	ce3e                	sw	a5,28(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000922c:	4732                	lw	a4,12(sp)
8000922e:	6785                	lui	a5,0x1
80009230:	97ba                	add	a5,a5,a4
80009232:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80009236:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80009238:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000923c:	46b2                	lw	a3,12(sp)
8000923e:	6785                	lui	a5,0x1
80009240:	97b6                	add	a5,a5,a3
80009242:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80009246:	4732                	lw	a4,12(sp)
80009248:	6785                	lui	a5,0x1
8000924a:	97ba                	add	a5,a5,a4
8000924c:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80009250:	6785                	lui	a5,0x1
80009252:	8f5d                	or	a4,a4,a5
80009254:	46b2                	lw	a3,12(sp)
80009256:	6785                	lui	a5,0x1
80009258:	97b6                	add	a5,a5,a3
8000925a:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Set end count */
    ptr->ADC16_CONFIG1 &= ~ADC16_ADC16_CONFIG1_COV_END_CNT_MASK;
8000925e:	4732                	lw	a4,12(sp)
80009260:	6785                	lui	a5,0x1
80009262:	97ba                	add	a5,a5,a4
80009264:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80009268:	77f9                	lui	a5,0xffffe
8000926a:	0ff78793          	addi	a5,a5,255 # ffffe0ff <__AHB_SRAM_segment_end__+0xfdf60ff>
8000926e:	8f7d                	and	a4,a4,a5
80009270:	46b2                	lw	a3,12(sp)
80009272:	6785                	lui	a5,0x1
80009274:	97b6                	add	a5,a5,a3
80009276:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
    ptr->ADC16_CONFIG1 |= ADC16_ADC16_CONFIG1_COV_END_CNT_SET(ADC16_SOC_MAX_CONV_CLK_NUM - config->res + 1);
8000927a:	4732                	lw	a4,12(sp)
8000927c:	6785                	lui	a5,0x1
8000927e:	97ba                	add	a5,a5,a4
80009280:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
80009284:	47a2                	lw	a5,8(sp)
80009286:	0007c783          	lbu	a5,0(a5)
8000928a:	86be                	mv	a3,a5
8000928c:	47d9                	li	a5,22
8000928e:	8f95                	sub	a5,a5,a3
80009290:	00879693          	slli	a3,a5,0x8
80009294:	6789                	lui	a5,0x2
80009296:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
8000929a:	8ff5                	and	a5,a5,a3
8000929c:	8f5d                	or	a4,a4,a5
8000929e:	46b2                	lw	a3,12(sp)
800092a0:	6785                	lui	a5,0x1
800092a2:	97b6                	add	a5,a5,a3
800092a4:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800092a8:	4732                	lw	a4,12(sp)
800092aa:	6785                	lui	a5,0x1
800092ac:	97ba                	add	a5,a5,a4
800092ae:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800092b2:	77fd                	lui	a5,0xfffff
800092b4:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
800092b6:	8f7d                	and	a4,a4,a5
800092b8:	46b2                	lw	a3,12(sp)
800092ba:	6785                	lui	a5,0x1
800092bc:	97b6                	add	a5,a5,a3
800092be:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800092c2:	4732                	lw	a4,12(sp)
800092c4:	6785                	lui	a5,0x1
800092c6:	97ba                	add	a5,a5,a4
800092c8:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800092cc:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
800092d0:	47f2                	lw	a5,28(sp)
800092d2:	8bbd                	andi	a5,a5,15
800092d4:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800092d6:	46b2                	lw	a3,12(sp)
800092d8:	6785                	lui	a5,0x1
800092da:	97b6                	add	a5,a5,a3
800092dc:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Do a calibration */
    adc16_do_calibration(ptr);
800092e0:	4532                	lw	a0,12(sp)
800092e2:	3ebd                	jal	80008e60 <adc16_do_calibration>

    return status_success;
800092e4:	4781                	li	a5,0

800092e6 <.L22>:
}
800092e6:	853e                	mv	a0,a5
800092e8:	50b2                	lw	ra,44(sp)
800092ea:	6145                	addi	sp,sp,48
800092ec:	8082                	ret

Disassembly of section .text.adc16_init_channel:

800092ee <adc16_init_channel>:

hpm_stat_t adc16_init_channel(ADC16_Type *ptr, adc16_channel_config_t *config)
{
800092ee:	1141                	addi	sp,sp,-16
800092f0:	c62a                	sw	a0,12(sp)
800092f2:	c42e                	sw	a1,8(sp)
    /* Check the specified channel number */
    if (ADC16_IS_CHANNEL_INVALID(config->ch)) {
800092f4:	47a2                	lw	a5,8(sp)
800092f6:	0007c703          	lbu	a4,0(a5)
800092fa:	47bd                	li	a5,15
800092fc:	00e7f463          	bgeu	a5,a4,80009304 <.L24>
        return status_invalid_argument;
80009300:	4789                	li	a5,2
80009302:	a849                	j	80009394 <.L25>

80009304 <.L24>:
    }

    /* Check sample cycle */
    if (ADC16_IS_CHANNEL_SAMPLE_CYCLE_INVALID(config->sample_cycle)) {
80009304:	47a2                	lw	a5,8(sp)
80009306:	479c                	lw	a5,8(a5)
80009308:	e399                	bnez	a5,8000930e <.L26>
        return status_invalid_argument;
8000930a:	4789                	li	a5,2
8000930c:	a061                	j	80009394 <.L25>

8000930e <.L26>:
    }

    /* Set warning threshold */
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
8000930e:	47a2                	lw	a5,8(sp)
80009310:	0027d783          	lhu	a5,2(a5)
80009314:	07c2                	slli	a5,a5,0x10
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80009316:	4722                	lw	a4,8(sp)
80009318:	00475703          	lhu	a4,4(a4)
8000931c:	86ba                	mv	a3,a4
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
8000931e:	4722                	lw	a4,8(sp)
80009320:	00074703          	lbu	a4,0(a4)
80009324:	863a                	mv	a2,a4
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
80009326:	00d7e733          	or	a4,a5,a3
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
8000932a:	46b2                	lw	a3,12(sp)
8000932c:	0c060793          	addi	a5,a2,192
80009330:	0792                	slli	a5,a5,0x4
80009332:	97b6                	add	a5,a5,a3
80009334:	c3d8                	sw	a4,4(a5)

    /* Set ADC sample cycles multiple */
    /* Set ADC sample cycles */
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80009336:	47a2                	lw	a5,8(sp)
80009338:	0077c783          	lbu	a5,7(a5)
8000933c:	00979713          	slli	a4,a5,0x9
80009340:	6785                	lui	a5,0x1
80009342:	e0078793          	addi	a5,a5,-512 # e00 <__NOR_CFG_OPTION_segment_size__+0x200>
80009346:	8f7d                	and	a4,a4,a5
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80009348:	47a2                	lw	a5,8(sp)
8000934a:	479c                	lw	a5,8(a5)
8000934c:	1ff7f793          	andi	a5,a5,511
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
80009350:	46a2                	lw	a3,8(sp)
80009352:	0006c683          	lbu	a3,0(a3)
80009356:	8636                	mv	a2,a3
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
80009358:	8f5d                	or	a4,a4,a5
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
8000935a:	46b2                	lw	a3,12(sp)
8000935c:	40060793          	addi	a5,a2,1024
80009360:	078a                	slli	a5,a5,0x2
80009362:	97b6                	add	a5,a5,a3
80009364:	c398                	sw	a4,0(a5)

    /* Enable watchdog interrupt */
    if (config->wdog_int_en) {
80009366:	47a2                	lw	a5,8(sp)
80009368:	0067c783          	lbu	a5,6(a5)
8000936c:	c39d                	beqz	a5,80009392 <.L27>
        ptr->INT_EN |= 1 << config->ch;
8000936e:	4732                	lw	a4,12(sp)
80009370:	6785                	lui	a5,0x1
80009372:	97ba                	add	a5,a5,a4
80009374:	1147a783          	lw	a5,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
80009378:	4722                	lw	a4,8(sp)
8000937a:	00074703          	lbu	a4,0(a4)
8000937e:	86ba                	mv	a3,a4
80009380:	4705                	li	a4,1
80009382:	00d71733          	sll	a4,a4,a3
80009386:	8f5d                	or	a4,a4,a5
80009388:	46b2                	lw	a3,12(sp)
8000938a:	6785                	lui	a5,0x1
8000938c:	97b6                	add	a5,a5,a3
8000938e:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>

80009392 <.L27>:
    }

    return status_success;
80009392:	4781                	li	a5,0

80009394 <.L25>:
}
80009394:	853e                	mv	a0,a5
80009396:	0141                	addi	sp,sp,16
80009398:	8082                	ret

Disassembly of section .text.adc16_set_pmt_config:

8000939a <adc16_set_pmt_config>:

    return status_success;
}

hpm_stat_t adc16_set_pmt_config(ADC16_Type *ptr, adc16_pmt_config_t *config)
{
8000939a:	1101                	addi	sp,sp,-32
8000939c:	c62a                	sw	a0,12(sp)
8000939e:	c42e                	sw	a1,8(sp)
    uint32_t temp = 0;
800093a0:	ce02                	sw	zero,28(sp)

    /* Check the specified trigger length */
    if (ADC16_IS_TRIG_LEN_INVLAID(config->trig_len)) {
800093a2:	47a2                	lw	a5,8(sp)
800093a4:	0097c703          	lbu	a4,9(a5)
800093a8:	4791                	li	a5,4
800093aa:	00e7f463          	bgeu	a5,a4,800093b2 <.L60>
        return status_invalid_argument;
800093ae:	4789                	li	a5,2
800093b0:	a851                	j	80009444 <.L61>

800093b2 <.L60>:
    }

    /* Check the trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(config->trig_ch)) {
800093b2:	47a2                	lw	a5,8(sp)
800093b4:	0087c703          	lbu	a4,8(a5)
800093b8:	47ad                	li	a5,11
800093ba:	00e7f463          	bgeu	a5,a4,800093c2 <.L62>
        return status_invalid_argument;
800093be:	4789                	li	a5,2
800093c0:	a051                	j	80009444 <.L61>

800093c2 <.L62>:
    }

    temp |= ADC16_CONFIG_TRIG_LEN_SET(config->trig_len - 1);
800093c2:	47a2                	lw	a5,8(sp)
800093c4:	0097c783          	lbu	a5,9(a5)
800093c8:	17fd                	addi	a5,a5,-1
800093ca:	07fa                	slli	a5,a5,0x1e
800093cc:	4772                	lw	a4,28(sp)
800093ce:	8fd9                	or	a5,a5,a4
800093d0:	ce3e                	sw	a5,28(sp)

800093d2 <.LBB3>:

    for (int i = 0; i < config->trig_len; i++) {
800093d2:	cc02                	sw	zero,24(sp)
800093d4:	a881                	j	80009424 <.L63>

800093d6 <.L65>:
        if (ADC16_IS_CHANNEL_INVALID(config->adc_ch[i])) {
800093d6:	4722                	lw	a4,8(sp)
800093d8:	47e2                	lw	a5,24(sp)
800093da:	97ba                	add	a5,a5,a4
800093dc:	0047c703          	lbu	a4,4(a5)
800093e0:	47bd                	li	a5,15
800093e2:	00e7f463          	bgeu	a5,a4,800093ea <.L64>
            return status_invalid_argument;
800093e6:	4789                	li	a5,2
800093e8:	a8b1                	j	80009444 <.L61>

800093ea <.L64>:
        }

        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
800093ea:	4722                	lw	a4,8(sp)
800093ec:	47e2                	lw	a5,24(sp)
800093ee:	97ba                	add	a5,a5,a4
800093f0:	0007c783          	lbu	a5,0(a5)
800093f4:	873e                	mv	a4,a5
800093f6:	47e2                	lw	a5,24(sp)
800093f8:	078e                	slli	a5,a5,0x3
800093fa:	0795                	addi	a5,a5,5
800093fc:	00f71733          	sll	a4,a4,a5
             |  config->adc_ch[i] << (ADC16_CONFIG_CHAN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE);
80009400:	46a2                	lw	a3,8(sp)
80009402:	47e2                	lw	a5,24(sp)
80009404:	97b6                	add	a5,a5,a3
80009406:	0047c783          	lbu	a5,4(a5)
8000940a:	86be                	mv	a3,a5
8000940c:	47e2                	lw	a5,24(sp)
8000940e:	078e                	slli	a5,a5,0x3
80009410:	00f697b3          	sll	a5,a3,a5
80009414:	8fd9                	or	a5,a5,a4
80009416:	873e                	mv	a4,a5
        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80009418:	47f2                	lw	a5,28(sp)
8000941a:	8fd9                	or	a5,a5,a4
8000941c:	ce3e                	sw	a5,28(sp)
    for (int i = 0; i < config->trig_len; i++) {
8000941e:	47e2                	lw	a5,24(sp)
80009420:	0785                	addi	a5,a5,1
80009422:	cc3e                	sw	a5,24(sp)

80009424 <.L63>:
80009424:	47a2                	lw	a5,8(sp)
80009426:	0097c783          	lbu	a5,9(a5)
8000942a:	873e                	mv	a4,a5
8000942c:	47e2                	lw	a5,24(sp)
8000942e:	fae7c4e3          	blt	a5,a4,800093d6 <.L65>

80009432 <.LBE3>:
    }

    ptr->CONFIG[config->trig_ch] = temp;
80009432:	47a2                	lw	a5,8(sp)
80009434:	0087c783          	lbu	a5,8(a5)
80009438:	4732                	lw	a4,12(sp)
8000943a:	078a                	slli	a5,a5,0x2
8000943c:	97ba                	add	a5,a5,a4
8000943e:	4772                	lw	a4,28(sp)
80009440:	c398                	sw	a4,0(a5)

    return status_success;
80009442:	4781                	li	a5,0

80009444 <.L61>:
}
80009444:	853e                	mv	a0,a5
80009446:	6105                	addi	sp,sp,32
80009448:	8082                	ret

Disassembly of section .text.adc16_enable_pmt_queue:

8000944a <adc16_enable_pmt_queue>:
    return status_success;
#endif
}

hpm_stat_t adc16_enable_pmt_queue(ADC16_Type *ptr, uint8_t trig_ch)
{
8000944a:	1141                	addi	sp,sp,-16
8000944c:	c62a                	sw	a0,12(sp)
8000944e:	87ae                	mv	a5,a1
80009450:	00f105a3          	sb	a5,11(sp)
    (void) ptr;
    /* Check the specified trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(trig_ch)) {
80009454:	00b14703          	lbu	a4,11(sp)
80009458:	47ad                	li	a5,11
8000945a:	00e7f463          	bgeu	a5,a4,80009462 <.L70>
        return status_invalid_argument;
8000945e:	4789                	li	a5,2
80009460:	a005                	j	80009480 <.L71>

80009462 <.L70>:
    }

#if defined(ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT) && ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT
    /* Set queue enable control */
    ptr->CONFIG[trig_ch] |= ADC16_CONFIG_QUEUE_EN_MASK;
80009462:	00b14783          	lbu	a5,11(sp)
80009466:	4732                	lw	a4,12(sp)
80009468:	078a                	slli	a5,a5,0x2
8000946a:	97ba                	add	a5,a5,a4
8000946c:	4398                	lw	a4,0(a5)
8000946e:	00b14783          	lbu	a5,11(sp)
80009472:	04076713          	ori	a4,a4,64
80009476:	46b2                	lw	a3,12(sp)
80009478:	078a                	slli	a5,a5,0x2
8000947a:	97b6                	add	a5,a5,a3
8000947c:	c398                	sw	a4,0(a5)
#endif

    return status_success;
8000947e:	4781                	li	a5,0

80009480 <.L71>:
}
80009480:	853e                	mv	a0,a5
80009482:	0141                	addi	sp,sp,16
80009484:	8082                	ret

Disassembly of section .text.pcfg_dcdc_set_voltage:

80009486 <pcfg_dcdc_set_voltage>:
{
80009486:	1101                	addi	sp,sp,-32
80009488:	c62a                	sw	a0,12(sp)
8000948a:	87ae                	mv	a5,a1
8000948c:	00f11523          	sh	a5,10(sp)
    hpm_stat_t stat = status_success;
80009490:	ce02                	sw	zero,28(sp)
    if ((mv < PCFG_SOC_DCDC_MIN_VOLTAGE_IN_MV) || (mv > PCFG_SOC_DCDC_MAX_VOLTAGE_IN_MV)) {
80009492:	00a15703          	lhu	a4,10(sp)
80009496:	25700793          	li	a5,599
8000949a:	00e7f863          	bgeu	a5,a4,800094aa <.L26>
8000949e:	00a15703          	lhu	a4,10(sp)
800094a2:	55f00793          	li	a5,1375
800094a6:	00e7f463          	bgeu	a5,a4,800094ae <.L27>

800094aa <.L26>:
        return status_invalid_argument;
800094aa:	4789                	li	a5,2
800094ac:	a831                	j	800094c8 <.L28>

800094ae <.L27>:
    ptr->DCDC_MODE = (ptr->DCDC_MODE & ~PCFG_DCDC_MODE_VOLT_MASK) | PCFG_DCDC_MODE_VOLT_SET(mv);
800094ae:	47b2                	lw	a5,12(sp)
800094b0:	4b98                	lw	a4,16(a5)
800094b2:	77fd                	lui	a5,0xfffff
800094b4:	8f7d                	and	a4,a4,a5
800094b6:	00a15683          	lhu	a3,10(sp)
800094ba:	6785                	lui	a5,0x1
800094bc:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
800094be:	8ff5                	and	a5,a5,a3
800094c0:	8f5d                	or	a4,a4,a5
800094c2:	47b2                	lw	a5,12(sp)
800094c4:	cb98                	sw	a4,16(a5)
    return stat;
800094c6:	47f2                	lw	a5,28(sp)

800094c8 <.L28>:
}
800094c8:	853e                	mv	a0,a5
800094ca:	6105                	addi	sp,sp,32
800094cc:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_counter_mode:

800094ce <qeiv2_config_z_phase_counter_mode>:
{
800094ce:	1141                	addi	sp,sp,-16
800094d0:	c62a                	sw	a0,12(sp)
800094d2:	87ae                	mv	a5,a1
800094d4:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ZCNTCFG_MASK) | QEIV2_CR_ZCNTCFG_SET(mode);
800094d8:	47b2                	lw	a5,12(sp)
800094da:	4398                	lw	a4,0(a5)
800094dc:	ffc007b7          	lui	a5,0xffc00
800094e0:	17fd                	addi	a5,a5,-1 # ffbfffff <__AHB_SRAM_segment_end__+0xf9f7fff>
800094e2:	8f7d                	and	a4,a4,a5
800094e4:	00b14783          	lbu	a5,11(sp)
800094e8:	01679693          	slli	a3,a5,0x16
800094ec:	004007b7          	lui	a5,0x400
800094f0:	8ff5                	and	a5,a5,a3
800094f2:	8f5d                	or	a4,a4,a5
800094f4:	47b2                	lw	a5,12(sp)
800094f6:	c398                	sw	a4,0(a5)
}
800094f8:	0001                	nop
800094fa:	0141                	addi	sp,sp,16
800094fc:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_calibration:

800094fe <qeiv2_config_z_phase_calibration>:
{
800094fe:	1101                	addi	sp,sp,-32
80009500:	c62a                	sw	a0,12(sp)
80009502:	c42e                	sw	a1,8(sp)
80009504:	87b2                	mv	a5,a2
80009506:	8736                	mv	a4,a3
80009508:	00f103a3          	sb	a5,7(sp)
8000950c:	87ba                	mv	a5,a4
8000950e:	00f10323          	sb	a5,6(sp)
    uint32_t tmp = qeiv2_x->CR;
80009512:	47b2                	lw	a5,12(sp)
80009514:	439c                	lw	a5,0(a5)
80009516:	ce3e                	sw	a5,28(sp)
    qeiv2_x->PHIDX = QEIV2_PHIDX_PHIDX_SET(phidx);
80009518:	47b2                	lw	a5,12(sp)
8000951a:	4722                	lw	a4,8(sp)
8000951c:	c7d8                	sw	a4,12(a5)
    if (enable) {
8000951e:	00714783          	lbu	a5,7(sp)
80009522:	c799                	beqz	a5,80009530 <.L8>
        tmp |= QEIV2_CR_PHCALIZ_MASK;
80009524:	4772                	lw	a4,28(sp)
80009526:	002007b7          	lui	a5,0x200
8000952a:	8fd9                	or	a5,a5,a4
8000952c:	ce3e                	sw	a5,28(sp)
8000952e:	a039                	j	8000953c <.L9>

80009530 <.L8>:
        tmp &= ~QEIV2_CR_PHCALIZ_MASK;
80009530:	4772                	lw	a4,28(sp)
80009532:	ffe007b7          	lui	a5,0xffe00
80009536:	17fd                	addi	a5,a5,-1 # ffdfffff <__AHB_SRAM_segment_end__+0xfbf7fff>
80009538:	8ff9                	and	a5,a5,a4
8000953a:	ce3e                	sw	a5,28(sp)

8000953c <.L9>:
    if (ignore_ab) {
8000953c:	00614783          	lbu	a5,6(sp)
80009540:	c799                	beqz	a5,8000954e <.L10>
        tmp |= QEIV2_CR_Z_ONLY_EN_MASK;
80009542:	4772                	lw	a4,28(sp)
80009544:	001007b7          	lui	a5,0x100
80009548:	8fd9                	or	a5,a5,a4
8000954a:	ce3e                	sw	a5,28(sp)
8000954c:	a039                	j	8000955a <.L11>

8000954e <.L10>:
        tmp &= ~QEIV2_CR_Z_ONLY_EN_MASK;
8000954e:	4772                	lw	a4,28(sp)
80009550:	fff007b7          	lui	a5,0xfff00
80009554:	17fd                	addi	a5,a5,-1 # ffefffff <__AHB_SRAM_segment_end__+0xfcf7fff>
80009556:	8ff9                	and	a5,a5,a4
80009558:	ce3e                	sw	a5,28(sp)

8000955a <.L11>:
    qeiv2_x->CR = tmp;
8000955a:	47b2                	lw	a5,12(sp)
8000955c:	4772                	lw	a4,28(sp)
8000955e:	c398                	sw	a4,0(a5)
}
80009560:	0001                	nop
80009562:	6105                	addi	sp,sp,32
80009564:	8082                	ret

Disassembly of section .text.qeiv2_set_work_mode:

80009566 <qeiv2_set_work_mode>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] mode @ref qeiv2_work_mode_t
 */
static inline void qeiv2_set_work_mode(QEIV2_Type *qeiv2_x, qeiv2_work_mode_t mode)
{
80009566:	1141                	addi	sp,sp,-16
80009568:	c62a                	sw	a0,12(sp)
8000956a:	87ae                	mv	a5,a1
8000956c:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ENCTYP_MASK) | QEIV2_CR_ENCTYP_SET(mode);
80009570:	47b2                	lw	a5,12(sp)
80009572:	439c                	lw	a5,0(a5)
80009574:	ff87f713          	andi	a4,a5,-8
80009578:	00b14783          	lbu	a5,11(sp)
8000957c:	8b9d                	andi	a5,a5,7
8000957e:	8f5d                	or	a4,a4,a5
80009580:	47b2                	lw	a5,12(sp)
80009582:	c398                	sw	a4,0(a5)
}
80009584:	0001                	nop
80009586:	0141                	addi	sp,sp,16
80009588:	8082                	ret

Disassembly of section .text.qeiv2_config_abz_uvw_signal_edge:

8000958a <qeiv2_config_abz_uvw_signal_edge>:
 * @param[in] sigz_en enable signal Z/W
 * @param[in] posedge_en enable rise edge
 * @param[in] negedge_en enable fall edge
 */
static inline void qeiv2_config_abz_uvw_signal_edge(QEIV2_Type *qeiv2_x, bool siga_en, bool sigb_en, bool sigz_en, bool posedge_en, bool negedge_en)
{
8000958a:	1141                	addi	sp,sp,-16
8000958c:	c62a                	sw	a0,12(sp)
8000958e:	852e                	mv	a0,a1
80009590:	85b2                	mv	a1,a2
80009592:	8636                	mv	a2,a3
80009594:	86ba                	mv	a3,a4
80009596:	873e                	mv	a4,a5
80009598:	87aa                	mv	a5,a0
8000959a:	00f105a3          	sb	a5,11(sp)
8000959e:	87ae                	mv	a5,a1
800095a0:	00f10523          	sb	a5,10(sp)
800095a4:	87b2                	mv	a5,a2
800095a6:	00f104a3          	sb	a5,9(sp)
800095aa:	87b6                	mv	a5,a3
800095ac:	00f10423          	sb	a5,8(sp)
800095b0:	87ba                	mv	a5,a4
800095b2:	00f103a3          	sb	a5,7(sp)
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
800095b6:	47b2                	lw	a5,12(sp)
800095b8:	1007a783          	lw	a5,256(a5)
800095bc:	fe07f713          	andi	a4,a5,-32
                                           | QEIV2_QEI_CFG_POSIDGE_EN_MASK | QEIV2_QEI_CFG_NEGEDGE_EN_MASK))
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
800095c0:	00b14683          	lbu	a3,11(sp)
800095c4:	00a14783          	lbu	a5,10(sp)
800095c8:	0786                	slli	a5,a5,0x1
800095ca:	8b89                	andi	a5,a5,2
800095cc:	8edd                	or	a3,a3,a5
800095ce:	00914783          	lbu	a5,9(sp)
800095d2:	078a                	slli	a5,a5,0x2
800095d4:	8b91                	andi	a5,a5,4
800095d6:	8edd                	or	a3,a3,a5
                     | QEIV2_QEI_CFG_POSIDGE_EN_SET(posedge_en) | QEIV2_QEI_CFG_NEGEDGE_EN_SET(negedge_en));
800095d8:	00814783          	lbu	a5,8(sp)
800095dc:	078e                	slli	a5,a5,0x3
800095de:	8ba1                	andi	a5,a5,8
800095e0:	8edd                	or	a3,a3,a5
800095e2:	00714783          	lbu	a5,7(sp)
800095e6:	0792                	slli	a5,a5,0x4
800095e8:	8bc1                	andi	a5,a5,16
800095ea:	8fd5                	or	a5,a5,a3
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
800095ec:	8f5d                	or	a4,a4,a5
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
800095ee:	47b2                	lw	a5,12(sp)
800095f0:	10e7a023          	sw	a4,256(a5)
}
800095f4:	0001                	nop
800095f6:	0141                	addi	sp,sp,16
800095f8:	8082                	ret

Disassembly of section .text.console_init:

800095fa <console_init>:
#include "hpm_uart_drv.h"

static UART_Type* g_console_uart = NULL;

hpm_stat_t console_init(console_config_t *cfg)
{
800095fa:	7139                	addi	sp,sp,-64
800095fc:	de06                	sw	ra,60(sp)
800095fe:	c62a                	sw	a0,12(sp)
    hpm_stat_t stat = status_fail;
80009600:	4785                	li	a5,1
80009602:	d63e                	sw	a5,44(sp)

    /* disable buffer in standard library */
    setvbuf(stdin, NULL, _IONBF, 0);
80009604:	012007b7          	lui	a5,0x1200
80009608:	0907a783          	lw	a5,144(a5) # 1200090 <stdin>
8000960c:	4681                	li	a3,0
8000960e:	4609                	li	a2,2
80009610:	4581                	li	a1,0
80009612:	853e                	mv	a0,a5
80009614:	2c41                	jal	800098a4 <setvbuf>
    setvbuf(stdout, NULL, _IONBF, 0);
80009616:	012007b7          	lui	a5,0x1200
8000961a:	08c7a783          	lw	a5,140(a5) # 120008c <stdout>
8000961e:	4681                	li	a3,0
80009620:	4609                	li	a2,2
80009622:	4581                	li	a1,0
80009624:	853e                	mv	a0,a5
80009626:	2cbd                	jal	800098a4 <setvbuf>

    if (cfg->type == CONSOLE_TYPE_UART) {
80009628:	47b2                	lw	a5,12(sp)
8000962a:	439c                	lw	a5,0(a5)
8000962c:	eba1                	bnez	a5,8000967c <.L2>

8000962e <.LBB2>:
        uart_config_t config = {0};
8000962e:	c802                	sw	zero,16(sp)
80009630:	ca02                	sw	zero,20(sp)
80009632:	cc02                	sw	zero,24(sp)
80009634:	ce02                	sw	zero,28(sp)
80009636:	d002                	sw	zero,32(sp)
80009638:	d202                	sw	zero,36(sp)
8000963a:	d402                	sw	zero,40(sp)
        uart_default_config((UART_Type *)cfg->base, &config);
8000963c:	47b2                	lw	a5,12(sp)
8000963e:	43dc                	lw	a5,4(a5)
80009640:	873e                	mv	a4,a5
80009642:	081c                	addi	a5,sp,16
80009644:	85be                	mv	a1,a5
80009646:	853a                	mv	a0,a4
80009648:	d53fe0ef          	jal	8000839a <uart_default_config>
        config.src_freq_in_hz = cfg->src_freq_in_hz;
8000964c:	47b2                	lw	a5,12(sp)
8000964e:	479c                	lw	a5,8(a5)
80009650:	c83e                	sw	a5,16(sp)
        config.baudrate = cfg->baudrate;
80009652:	47b2                	lw	a5,12(sp)
80009654:	47dc                	lw	a5,12(a5)
80009656:	ca3e                	sw	a5,20(sp)
        stat = uart_init((UART_Type *)cfg->base, &config);
80009658:	47b2                	lw	a5,12(sp)
8000965a:	43dc                	lw	a5,4(a5)
8000965c:	873e                	mv	a4,a5
8000965e:	081c                	addi	a5,sp,16
80009660:	85be                	mv	a1,a5
80009662:	853a                	mv	a0,a4
80009664:	8edfb0ef          	jal	80004f50 <uart_init>
80009668:	d62a                	sw	a0,44(sp)
        if (status_success == stat) {
8000966a:	57b2                	lw	a5,44(sp)
8000966c:	eb81                	bnez	a5,8000967c <.L2>
            g_console_uart = (UART_Type *)cfg->base;
8000966e:	47b2                	lw	a5,12(sp)
80009670:	43dc                	lw	a5,4(a5)
80009672:	873e                	mv	a4,a5
80009674:	012007b7          	lui	a5,0x1200
80009678:	06e7a023          	sw	a4,96(a5) # 1200060 <g_console_uart>

8000967c <.L2>:
        }
    }

    return stat;
8000967c:	57b2                	lw	a5,44(sp)
}
8000967e:	853e                	mv	a0,a5
80009680:	50f2                	lw	ra,60(sp)
80009682:	6121                	addi	sp,sp,64
80009684:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_write:

80009686 <__SEGGER_RTL_X_file_write>:
__attribute__((used)) FILE *stdin  = &__SEGGER_RTL_stdin_file;  /* NOTE: Provide implementation of stdin for RTL. */
__attribute__((used)) FILE *stdout = &__SEGGER_RTL_stdout_file; /* NOTE: Provide implementation of stdout for RTL. */
__attribute__((used)) FILE *stderr = &__SEGGER_RTL_stderr_file; /* NOTE: Provide implementation of stderr for RTL. */

__attribute__((used)) int __SEGGER_RTL_X_file_write(__SEGGER_RTL_FILE *file, const char *data, unsigned int size)
{
80009686:	7179                	addi	sp,sp,-48
80009688:	d606                	sw	ra,44(sp)
8000968a:	c62a                	sw	a0,12(sp)
8000968c:	c42e                	sw	a1,8(sp)
8000968e:	c232                	sw	a2,4(sp)
    unsigned int count;
    (void)file;
    for (count = 0; count < size; count++) {
80009690:	ce02                	sw	zero,28(sp)
80009692:	a0b9                	j	800096e0 <.L13>

80009694 <.L17>:
        if (data[count] == '\n') {
80009694:	4722                	lw	a4,8(sp)
80009696:	47f2                	lw	a5,28(sp)
80009698:	97ba                	add	a5,a5,a4
8000969a:	0007c703          	lbu	a4,0(a5)
8000969e:	47a9                	li	a5,10
800096a0:	00f71d63          	bne	a4,a5,800096ba <.L20>
            while (status_success != uart_send_byte(g_console_uart, '\r')) {
800096a4:	0001                	nop

800096a6 <.L15>:
800096a6:	012007b7          	lui	a5,0x1200
800096aa:	0607a783          	lw	a5,96(a5) # 1200060 <g_console_uart>
800096ae:	45b5                	li	a1,13
800096b0:	853e                	mv	a0,a5
800096b2:	a6bfb0ef          	jal	8000511c <uart_send_byte>
800096b6:	87aa                	mv	a5,a0
800096b8:	f7fd                	bnez	a5,800096a6 <.L15>

800096ba <.L20>:
            }
        }
        while (status_success != uart_send_byte(g_console_uart, data[count])) {
800096ba:	0001                	nop

800096bc <.L16>:
800096bc:	012007b7          	lui	a5,0x1200
800096c0:	0607a683          	lw	a3,96(a5) # 1200060 <g_console_uart>
800096c4:	4722                	lw	a4,8(sp)
800096c6:	47f2                	lw	a5,28(sp)
800096c8:	97ba                	add	a5,a5,a4
800096ca:	0007c783          	lbu	a5,0(a5)
800096ce:	85be                	mv	a1,a5
800096d0:	8536                	mv	a0,a3
800096d2:	a4bfb0ef          	jal	8000511c <uart_send_byte>
800096d6:	87aa                	mv	a5,a0
800096d8:	f3f5                	bnez	a5,800096bc <.L16>
    for (count = 0; count < size; count++) {
800096da:	47f2                	lw	a5,28(sp)
800096dc:	0785                	addi	a5,a5,1
800096de:	ce3e                	sw	a5,28(sp)

800096e0 <.L13>:
800096e0:	4772                	lw	a4,28(sp)
800096e2:	4792                	lw	a5,4(sp)
800096e4:	faf768e3          	bltu	a4,a5,80009694 <.L17>
        }
    }
    while (status_success != uart_flush(g_console_uart)) {
800096e8:	0001                	nop

800096ea <.L18>:
800096ea:	012007b7          	lui	a5,0x1200
800096ee:	0607a783          	lw	a5,96(a5) # 1200060 <g_console_uart>
800096f2:	853e                	mv	a0,a5
800096f4:	f9ffe0ef          	jal	80008692 <uart_flush>
800096f8:	87aa                	mv	a5,a0
800096fa:	fbe5                	bnez	a5,800096ea <.L18>
    }
    return count;
800096fc:	47f2                	lw	a5,28(sp)

}
800096fe:	853e                	mv	a0,a5
80009700:	50b2                	lw	ra,44(sp)
80009702:	6145                	addi	sp,sp,48
80009704:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_stat:

80009706 <__SEGGER_RTL_X_file_stat>:
    }
    return 1;
}

__attribute__((used)) int __SEGGER_RTL_X_file_stat(__SEGGER_RTL_FILE *stream)
{
80009706:	1141                	addi	sp,sp,-16
80009708:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 0;
8000970a:	4781                	li	a5,0
}
8000970c:	853e                	mv	a0,a5
8000970e:	0141                	addi	sp,sp,16
80009710:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_bufsize:

80009712 <__SEGGER_RTL_X_file_bufsize>:

__attribute__((used)) int __SEGGER_RTL_X_file_bufsize(__SEGGER_RTL_FILE *stream)
{
80009712:	1141                	addi	sp,sp,-16
80009714:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 1;
80009716:	4785                	li	a5,1
}
80009718:	853e                	mv	a0,a5
8000971a:	0141                	addi	sp,sp,16
8000971c:	8082                	ret

Disassembly of section .text.qeiv2_get_current_count:

8000971e <qeiv2_get_current_count>:
{
8000971e:	1141                	addi	sp,sp,-16
80009720:	c62a                	sw	a0,12(sp)
80009722:	87ae                	mv	a5,a1
80009724:	00f105a3          	sb	a5,11(sp)
    return *(&qeiv2_x->COUNT[QEIV2_COUNT_CURRENT].Z + type);
80009728:	47b2                	lw	a5,12(sp)
8000972a:	03078713          	addi	a4,a5,48
8000972e:	00b14783          	lbu	a5,11(sp)
80009732:	078a                	slli	a5,a5,0x2
80009734:	97ba                	add	a5,a5,a4
80009736:	439c                	lw	a5,0(a5)
}
80009738:	853e                	mv	a0,a5
8000973a:	0141                	addi	sp,sp,16
8000973c:	8082                	ret

Disassembly of section .text.qeiv2_get_current_phase_phcnt:

8000973e <qeiv2_get_current_phase_phcnt>:
{
8000973e:	1101                	addi	sp,sp,-32
80009740:	ce06                	sw	ra,28(sp)
80009742:	c62a                	sw	a0,12(sp)
    return QEIV2_COUNT_PH_PHCNT_GET(qeiv2_get_current_count(qeiv2_x, qeiv2_counter_type_phase));
80009744:	4585                	li	a1,1
80009746:	4532                	lw	a0,12(sp)
80009748:	3fd9                	jal	8000971e <qeiv2_get_current_count>
8000974a:	872a                	mv	a4,a0
8000974c:	002007b7          	lui	a5,0x200
80009750:	17fd                	addi	a5,a5,-1 # 1fffff <__AXI_SRAM_segment_size__+0x17ffff>
80009752:	8ff9                	and	a5,a5,a4
}
80009754:	853e                	mv	a0,a5
80009756:	40f2                	lw	ra,28(sp)
80009758:	6105                	addi	sp,sp,32
8000975a:	8082                	ret

Disassembly of section .text.libc.__riscv_save_12:

8000975c <__riscv_save_12>:
8000975c:	7139                	addi	sp,sp,-64
8000975e:	4301                	li	t1,0
80009760:	c66e                	sw	s11,12(sp)
80009762:	a019                	j	80009768 <.L__riscv_save_s10_down>

80009764 <__riscv_save_10>:
80009764:	7139                	addi	sp,sp,-64
80009766:	4341                	li	t1,16

80009768 <.L__riscv_save_s10_down>:
80009768:	c86a                	sw	s10,16(sp)
8000976a:	ca66                	sw	s9,20(sp)
8000976c:	cc62                	sw	s8,24(sp)
8000976e:	ce5e                	sw	s7,28(sp)
80009770:	a021                	j	80009778 <.L__riscv_save_s6_down>

80009772 <__riscv_save_4>:
80009772:	7139                	addi	sp,sp,-64
80009774:	02000313          	li	t1,32

80009778 <.L__riscv_save_s6_down>:
80009778:	d05a                	sw	s6,32(sp)
8000977a:	d256                	sw	s5,36(sp)
8000977c:	d452                	sw	s4,40(sp)
8000977e:	d64e                	sw	s3,44(sp)
80009780:	d84a                	sw	s2,48(sp)
80009782:	da26                	sw	s1,52(sp)
80009784:	dc22                	sw	s0,56(sp)
80009786:	de06                	sw	ra,60(sp)
80009788:	911a                	add	sp,sp,t1
8000978a:	8282                	jr	t0

Disassembly of section .text.libc.__riscv_restore_12:

8000978c <__riscv_restore_12>:
8000978c:	4db2                	lw	s11,12(sp)
8000978e:	0141                	addi	sp,sp,16

80009790 <__riscv_restore_11>:
80009790:	4d02                	lw	s10,0(sp)

80009792 <__riscv_restore_10>:
80009792:	4c92                	lw	s9,4(sp)

80009794 <__riscv_restore_9>:
80009794:	4c22                	lw	s8,8(sp)

80009796 <__riscv_restore_8>:
80009796:	4bb2                	lw	s7,12(sp)
80009798:	0141                	addi	sp,sp,16

8000979a <__riscv_restore_7>:
8000979a:	4b02                	lw	s6,0(sp)

8000979c <__riscv_restore_6>:
8000979c:	4a92                	lw	s5,4(sp)

8000979e <__riscv_restore_5>:
8000979e:	4a22                	lw	s4,8(sp)

800097a0 <__riscv_restore_4>:
800097a0:	49b2                	lw	s3,12(sp)
800097a2:	0141                	addi	sp,sp,16

800097a4 <__riscv_restore_3>:
800097a4:	4902                	lw	s2,0(sp)

800097a6 <__riscv_restore_2>:
800097a6:	4492                	lw	s1,4(sp)

800097a8 <__riscv_restore_1>:
800097a8:	4422                	lw	s0,8(sp)

800097aa <__riscv_restore_0>:
800097aa:	40b2                	lw	ra,12(sp)
800097ac:	0141                	addi	sp,sp,16
800097ae:	8082                	ret

Disassembly of section .text.libc.itoa:

800097b0 <itoa>:
800097b0:	1141                	addi	sp,sp,-16
800097b2:	c606                	sw	ra,12(sp)
800097b4:	c422                	sw	s0,8(sp)
800097b6:	842e                	mv	s0,a1
800097b8:	00055963          	bgez	a0,800097ca <itoa+0x1a>
800097bc:	45a9                	li	a1,10
800097be:	00b61663          	bne	a2,a1,800097ca <itoa+0x1a>
800097c2:	4629                	li	a2,10
800097c4:	4685                	li	a3,1
800097c6:	85a2                	mv	a1,s0
800097c8:	a019                	j	800097ce <itoa+0x1e>
800097ca:	85a2                	mv	a1,s0
800097cc:	4681                	li	a3,0
800097ce:	af6fc0ef          	jal	80005ac4 <__SEGGER_RTL_xtoa>
800097d2:	8522                	mv	a0,s0
800097d4:	40b2                	lw	ra,12(sp)
800097d6:	4422                	lw	s0,8(sp)
800097d8:	0141                	addi	sp,sp,16
800097da:	8082                	ret

Disassembly of section .text.libc.abort:

800097dc <abort>:
800097dc:	1141                	addi	sp,sp,-16
800097de:	c606                	sw	ra,12(sp)
800097e0:	4501                	li	a0,0
800097e2:	2011                	jal	800097e6 <raise>
800097e4:	bff5                	j	800097e0 <abort+0x4>

Disassembly of section .text.libc.raise:

800097e6 <raise>:
800097e6:	1141                	addi	sp,sp,-16
800097e8:	c606                	sw	ra,12(sp)
800097ea:	4615                	li	a2,5
800097ec:	55fd                	li	a1,-1
800097ee:	04a66163          	bltu	a2,a0,80009830 <raise+0x4a>
800097f2:	00251693          	slli	a3,a0,0x2
800097f6:	01200637          	lui	a2,0x1200
800097fa:	02060613          	addi	a2,a2,32 # 1200020 <__SEGGER_RTL_aSigTab>
800097fe:	96b2                	add	a3,a3,a2
80009800:	4290                	lw	a2,0(a3)
80009802:	80006737          	lui	a4,0x80006
80009806:	b8070713          	addi	a4,a4,-1152 # 80005b80 <__SEGGER_RTL_SIGNAL_SIG_IGN>
8000980a:	c298                	sw	a4,0(a3)
8000980c:	c615                	beqz	a2,80009838 <raise+0x52>
8000980e:	800067b7          	lui	a5,0x80006
80009812:	b7e78793          	addi	a5,a5,-1154 # 80005b7e <__SEGGER_RTL_SIGNAL_SIG_ERR>
80009816:	00f60d63          	beq	a2,a5,80009830 <raise+0x4a>
8000981a:	00e60a63          	beq	a2,a4,8000982e <raise+0x48>
8000981e:	800065b7          	lui	a1,0x80006
80009822:	b7c58593          	addi	a1,a1,-1156 # 80005b7c <__SEGGER_RTL_SIGNAL_SIG_DFL>
80009826:	00b60963          	beq	a2,a1,80009838 <raise+0x52>
8000982a:	c28c                	sw	a1,0(a3)
8000982c:	9602                	jalr	a2
8000982e:	4581                	li	a1,0
80009830:	852e                	mv	a0,a1
80009832:	40b2                	lw	ra,12(sp)
80009834:	0141                	addi	sp,sp,16
80009836:	8082                	ret
80009838:	4505                	li	a0,1
8000983a:	82bf90ef          	jal	80003064 <exit>

Disassembly of section .text.libc.__SEGGER_RTL_puts_no_nl:

8000983e <__SEGGER_RTL_puts_no_nl>:
8000983e:	1141                	addi	sp,sp,-16
80009840:	c606                	sw	ra,12(sp)
80009842:	c422                	sw	s0,8(sp)
80009844:	c226                	sw	s1,4(sp)
80009846:	012005b7          	lui	a1,0x1200
8000984a:	08c5a403          	lw	s0,140(a1) # 120008c <stdout>
8000984e:	84aa                	mv	s1,a0
80009850:	35f000ef          	jal	8000a3ae <strlen>
80009854:	862a                	mv	a2,a0
80009856:	8522                	mv	a0,s0
80009858:	85a6                	mv	a1,s1
8000985a:	40b2                	lw	ra,12(sp)
8000985c:	4422                	lw	s0,8(sp)
8000985e:	4492                	lw	s1,4(sp)
80009860:	0141                	addi	sp,sp,16
80009862:	b515                	j	80009686 <__SEGGER_RTL_X_file_write>

Disassembly of section .text.libc.fwrite:

80009864 <fwrite>:
80009864:	1101                	addi	sp,sp,-32
80009866:	ce06                	sw	ra,28(sp)
80009868:	cc22                	sw	s0,24(sp)
8000986a:	ca26                	sw	s1,20(sp)
8000986c:	c84a                	sw	s2,16(sp)
8000986e:	c64e                	sw	s3,12(sp)
80009870:	84b6                	mv	s1,a3
80009872:	89b2                	mv	s3,a2
80009874:	842e                	mv	s0,a1
80009876:	892a                	mv	s2,a0
80009878:	8536                	mv	a0,a3
8000987a:	3571                	jal	80009706 <__SEGGER_RTL_X_file_stat>
8000987c:	00054663          	bltz	a0,80009888 <fwrite+0x24>
80009880:	02898633          	mul	a2,s3,s0
80009884:	00867463          	bgeu	a2,s0,8000988c <fwrite+0x28>
80009888:	4501                	li	a0,0
8000988a:	a031                	j	80009896 <fwrite+0x32>
8000988c:	8526                	mv	a0,s1
8000988e:	85ca                	mv	a1,s2
80009890:	3bdd                	jal	80009686 <__SEGGER_RTL_X_file_write>
80009892:	02855533          	divu	a0,a0,s0
80009896:	40f2                	lw	ra,28(sp)
80009898:	4462                	lw	s0,24(sp)
8000989a:	44d2                	lw	s1,20(sp)
8000989c:	4942                	lw	s2,16(sp)
8000989e:	49b2                	lw	s3,12(sp)
800098a0:	6105                	addi	sp,sp,32
800098a2:	8082                	ret

Disassembly of section .text.libc.setvbuf:

800098a4 <setvbuf>:
800098a4:	4501                	li	a0,0
800098a6:	8082                	ret

Disassembly of section .text.libc.__fixunssfdi:

800098a8 <__fixunssfdi>:
800098a8:	e0050553          	fmv.x.w	a0,fa0
800098ac:	04054a63          	bltz	a0,80009900 <.L__fixunssfdi_zero_result>
800098b0:	00151613          	slli	a2,a0,0x1
800098b4:	8261                	srli	a2,a2,0x18
800098b6:	f8160613          	addi	a2,a2,-127
800098ba:	04064363          	bltz	a2,80009900 <.L__fixunssfdi_zero_result>
800098be:	800006b7          	lui	a3,0x80000
800098c2:	02000293          	li	t0,32
800098c6:	00565b63          	bge	a2,t0,800098dc <.L__fixunssfdi_long_shift>
800098ca:	40c00633          	neg	a2,a2
800098ce:	067d                	addi	a2,a2,31
800098d0:	0522                	slli	a0,a0,0x8
800098d2:	8d55                	or	a0,a0,a3
800098d4:	00c55533          	srl	a0,a0,a2
800098d8:	4581                	li	a1,0
800098da:	8082                	ret

800098dc <.L__fixunssfdi_long_shift>:
800098dc:	40c00633          	neg	a2,a2
800098e0:	03f60613          	addi	a2,a2,63
800098e4:	02064163          	bltz	a2,80009906 <.L__fixunssfdi_overflow_result>
800098e8:	00851593          	slli	a1,a0,0x8
800098ec:	8dd5                	or	a1,a1,a3
800098ee:	4501                	li	a0,0
800098f0:	c619                	beqz	a2,800098fe <.L__fixunssfdi_shift_32>
800098f2:	40c006b3          	neg	a3,a2
800098f6:	00d59533          	sll	a0,a1,a3
800098fa:	00c5d5b3          	srl	a1,a1,a2

800098fe <.L__fixunssfdi_shift_32>:
800098fe:	8082                	ret

80009900 <.L__fixunssfdi_zero_result>:
80009900:	4501                	li	a0,0
80009902:	4581                	li	a1,0
80009904:	8082                	ret

80009906 <.L__fixunssfdi_overflow_result>:
80009906:	557d                	li	a0,-1
80009908:	55fd                	li	a1,-1
8000990a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ldouble_to_double:

8000990c <__SEGGER_RTL_ldouble_to_double>:
8000990c:	00169793          	slli	a5,a3,0x1
80009910:	453d                	li	a0,15
80009912:	83c5                	srli	a5,a5,0x11
80009914:	052a                	slli	a0,a0,0xa
80009916:	80000837          	lui	a6,0x80000
8000991a:	00f56663          	bltu	a0,a5,80009926 <__SEGGER_RTL_ldouble_to_double+0x1a>
8000991e:	4501                	li	a0,0
80009920:	0106f5b3          	and	a1,a3,a6
80009924:	8082                	ret
80009926:	5545                	li	a0,-15
80009928:	6711                	lui	a4,0x4
8000992a:	052a                	slli	a0,a0,0xa
8000992c:	953e                	add	a0,a0,a5
8000992e:	3ff70713          	addi	a4,a4,1023 # 43ff <__HEAPSIZE__+0x3ff>
80009932:	83a9                	srli	a5,a5,0xa
80009934:	00e50963          	beq	a0,a4,80009946 <__SEGGER_RTL_ldouble_to_double+0x3a>
80009938:	0117b713          	sltiu	a4,a5,17
8000993c:	40e00733          	neg	a4,a4
80009940:	8ef9                	and	a3,a3,a4
80009942:	8e79                	and	a2,a2,a4
80009944:	8df9                	and	a1,a1,a4
80009946:	4741                	li	a4,16
80009948:	00f77463          	bgeu	a4,a5,80009950 <__SEGGER_RTL_ldouble_to_double+0x44>
8000994c:	7ff00513          	li	a0,2047
80009950:	0106f733          	and	a4,a3,a6
80009954:	0552                	slli	a0,a0,0x14
80009956:	8d59                	or	a0,a0,a4
80009958:	01c65713          	srli	a4,a2,0x1c
8000995c:	0692                	slli	a3,a3,0x4
8000995e:	0612                	slli	a2,a2,0x4
80009960:	01c5d793          	srli	a5,a1,0x1c
80009964:	8ed9                	or	a3,a3,a4
80009966:	06b2                	slli	a3,a3,0xc
80009968:	00c6d593          	srli	a1,a3,0xc
8000996c:	8dc9                	or	a1,a1,a0
8000996e:	00f66533          	or	a0,a2,a5
80009972:	8082                	ret

Disassembly of section .text.libc.__trunctfsf2:

80009974 <__trunctfsf2>:
80009974:	1141                	addi	sp,sp,-16
80009976:	c606                	sw	ra,12(sp)
80009978:	4118                	lw	a4,0(a0)
8000997a:	414c                	lw	a1,4(a0)
8000997c:	4510                	lw	a2,8(a0)
8000997e:	4554                	lw	a3,12(a0)
80009980:	853a                	mv	a0,a4
80009982:	3769                	jal	8000990c <__SEGGER_RTL_ldouble_to_double>
80009984:	b44fc0ef          	jal	80005cc8 <__truncdfsf2>
80009988:	40b2                	lw	ra,12(sp)
8000998a:	0141                	addi	sp,sp,16
8000998c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_signbit:

8000998e <__SEGGER_RTL_float32_signbit>:
8000998e:	e0050553          	fmv.x.w	a0,fa0
80009992:	817d                	srli	a0,a0,0x1f
80009994:	8082                	ret

Disassembly of section .text.libc.ldexpf:

80009996 <ldexpf>:
80009996:	e00505d3          	fmv.x.w	a1,fa0
8000999a:	00159613          	slli	a2,a1,0x1
8000999e:	8261                	srli	a2,a2,0x18
800099a0:	f0160693          	addi	a3,a2,-255
800099a4:	f0200713          	li	a4,-254
800099a8:	02e6ec63          	bltu	a3,a4,800099e0 <ldexpf+0x4a>
800099ac:	9532                	add	a0,a0,a2
800099ae:	fff50613          	addi	a2,a0,-1 # f03fffff <__AHB_SRAM_segment_end__+0x1f7fff>
800099b2:	0fd00693          	li	a3,253
800099b6:	00c6e963          	bltu	a3,a2,800099c8 <ldexpf+0x32>
800099ba:	80800637          	lui	a2,0x80800
800099be:	167d                	addi	a2,a2,-1 # 807fffff <__FLASH_segment_used_end__+0x7f4ff7>
800099c0:	8df1                	and	a1,a1,a2
800099c2:	055e                	slli	a0,a0,0x17
800099c4:	8d4d                	or	a0,a0,a1
800099c6:	a819                	j	800099dc <ldexpf+0x46>
800099c8:	00152513          	slti	a0,a0,1
800099cc:	80000637          	lui	a2,0x80000
800099d0:	8df1                	and	a1,a1,a2
800099d2:	157d                	addi	a0,a0,-1
800099d4:	7f800637          	lui	a2,0x7f800
800099d8:	8d71                	and	a0,a0,a2
800099da:	8d4d                	or	a0,a0,a1
800099dc:	f0050553          	fmv.w.x	fa0,a0
800099e0:	8082                	ret

Disassembly of section .text.libc.floorf:

800099e2 <floorf>:
800099e2:	e0050553          	fmv.x.w	a0,fa0
800099e6:	e00515d3          	fclass.s	a1,fa0
800099ea:	00151613          	slli	a2,a0,0x1
800099ee:	3bd5f693          	andi	a3,a1,957
800099f2:	01865593          	srli	a1,a2,0x18
800099f6:	eea9                	bnez	a3,80009a50 <floorf+0x6e>
800099f8:	07e00613          	li	a2,126
800099fc:	00b66763          	bltu	a2,a1,80009a0a <floorf+0x28>
80009a00:	04055563          	bgez	a0,80009a4a <floorf+0x68>
80009a04:	bf800537          	lui	a0,0xbf800
80009a08:	a835                	j	80009a44 <floorf+0x62>
80009a0a:	09500613          	li	a2,149
80009a0e:	02b66d63          	bltu	a2,a1,80009a48 <floorf+0x66>
80009a12:	f8158593          	addi	a1,a1,-127
80009a16:	ff800637          	lui	a2,0xff800
80009a1a:	00052693          	slti	a3,a0,0
80009a1e:	40b65633          	sra	a2,a2,a1
80009a22:	8e69                	and	a2,a2,a0
80009a24:	00b51533          	sll	a0,a0,a1
80009a28:	0016c693          	xori	a3,a3,1
80009a2c:	0526                	slli	a0,a0,0x9
80009a2e:	8125                	srli	a0,a0,0x9
80009a30:	00153513          	seqz	a0,a0
80009a34:	8d55                	or	a0,a0,a3
80009a36:	008006b7          	lui	a3,0x800
80009a3a:	00b6d5b3          	srl	a1,a3,a1
80009a3e:	157d                	addi	a0,a0,-1 # bf7fffff <__FLASH_segment_end__+0x3e7fffff>
80009a40:	8d6d                	and	a0,a0,a1
80009a42:	9532                	add	a0,a0,a2
80009a44:	f0050553          	fmv.w.x	fa0,a0
80009a48:	8082                	ret
80009a4a:	f0000553          	fmv.w.x	fa0,zero
80009a4e:	8082                	ret
80009a50:	f9f5                	bnez	a1,80009a44 <floorf+0x62>
80009a52:	800005b7          	lui	a1,0x80000
80009a56:	8d6d                	and	a0,a0,a1
80009a58:	b7f5                	j	80009a44 <floorf+0x62>

Disassembly of section .text.libc.__udivdi3:

80009a5a <__udivdi3>:
80009a5a:	872e                	mv	a4,a1
80009a5c:	e2b1                	bnez	a3,80009aa0 <__udivdi3+0x46>
80009a5e:	2a070863          	beqz	a4,80009d0e <__udivdi3+0x2b4>
80009a62:	01865793          	srli	a5,a2,0x18
80009a66:	8fd5                	or	a5,a5,a3
80009a68:	ef85                	bnez	a5,80009aa0 <__udivdi3+0x46>
80009a6a:	00563813          	sltiu	a6,a2,5
80009a6e:	0016b793          	seqz	a5,a3
80009a72:	0107f7b3          	and	a5,a5,a6
80009a76:	3c078363          	beqz	a5,80009e3c <__udivdi3+0x3e2>
80009a7a:	4689                	li	a3,2
80009a7c:	3ec6ce63          	blt	a3,a2,80009e78 <__udivdi3+0x41e>
80009a80:	4785                	li	a5,1
80009a82:	86aa                	mv	a3,a0
80009a84:	28f60f63          	beq	a2,a5,80009d22 <__udivdi3+0x2c8>
80009a88:	4681                	li	a3,0
80009a8a:	4789                	li	a5,2
80009a8c:	4701                	li	a4,0
80009a8e:	28f61a63          	bne	a2,a5,80009d22 <__udivdi3+0x2c8>
80009a92:	8105                	srli	a0,a0,0x1
80009a94:	01f59693          	slli	a3,a1,0x1f
80009a98:	8ec9                	or	a3,a3,a0
80009a9a:	0015d713          	srli	a4,a1,0x1
80009a9e:	a451                	j	80009d22 <__udivdi3+0x2c8>
80009aa0:	14068e63          	beqz	a3,80009bfc <__udivdi3+0x1a2>
80009aa4:	0106d813          	srli	a6,a3,0x10
80009aa8:	00155293          	srli	t0,a0,0x1
80009aac:	01f59713          	slli	a4,a1,0x1f
80009ab0:	0015d893          	srli	a7,a1,0x1
80009ab4:	00165313          	srli	t1,a2,0x1
80009ab8:	8000a3b7          	lui	t2,0x8000a
80009abc:	f4638393          	addi	t2,t2,-186 # 80009f46 <__SEGGER_RTL_Moeller_inverse_lut>
80009ac0:	00183793          	seqz	a5,a6
80009ac4:	00e2e2b3          	or	t0,t0,a4
80009ac8:	00479813          	slli	a6,a5,0x4
80009acc:	010697b3          	sll	a5,a3,a6
80009ad0:	0187d713          	srli	a4,a5,0x18
80009ad4:	00173713          	seqz	a4,a4
80009ad8:	070e                	slli	a4,a4,0x3
80009ada:	00e79e33          	sll	t3,a5,a4
80009ade:	00e86833          	or	a6,a6,a4
80009ae2:	01ce5793          	srli	a5,t3,0x1c
80009ae6:	0017b793          	seqz	a5,a5
80009aea:	078a                	slli	a5,a5,0x2
80009aec:	00fe1e33          	sll	t3,t3,a5
80009af0:	00f86833          	or	a6,a6,a5
80009af4:	01ee5713          	srli	a4,t3,0x1e
80009af8:	00173713          	seqz	a4,a4
80009afc:	0706                	slli	a4,a4,0x1
80009afe:	00ee17b3          	sll	a5,t3,a4
80009b02:	00e86733          	or	a4,a6,a4
80009b06:	fff7c793          	not	a5,a5
80009b0a:	83fd                	srli	a5,a5,0x1f
80009b0c:	8f5d                	or	a4,a4,a5
80009b0e:	00e697b3          	sll	a5,a3,a4
80009b12:	01f74813          	xori	a6,a4,31
80009b16:	01035733          	srl	a4,t1,a6
80009b1a:	00e7efb3          	or	t6,a5,a4
80009b1e:	001ff313          	andi	t1,t6,1
80009b22:	016fd713          	srli	a4,t6,0x16
80009b26:	0706                	slli	a4,a4,0x1
80009b28:	971e                	add	a4,a4,t2
80009b2a:	c0075383          	lhu	t2,-1024(a4)
80009b2e:	00bfd713          	srli	a4,t6,0xb
80009b32:	001fde13          	srli	t3,t6,0x1
80009b36:	00170e93          	addi	t4,a4,1
80009b3a:	02738733          	mul	a4,t2,t2
80009b3e:	03d73eb3          	mulhu	t4,a4,t4
80009b42:	8f7e                	mv	t5,t6
80009b44:	9e1a                	add	t3,t3,t1
80009b46:	40600333          	neg	t1,t1
80009b4a:	0392                	slli	t2,t2,0x4
80009b4c:	fffec713          	not	a4,t4
80009b50:	93ba                	add	t2,t2,a4
80009b52:	0013d713          	srli	a4,t2,0x1
80009b56:	00e37333          	and	t1,t1,a4
80009b5a:	87fe                	mv	a5,t6
80009b5c:	03c38733          	mul	a4,t2,t3
80009b60:	40e30733          	sub	a4,t1,a4
80009b64:	00f39313          	slli	t1,t2,0xf
80009b68:	02e3b733          	mulhu	a4,t2,a4
80009b6c:	8305                	srli	a4,a4,0x1
80009b6e:	00e30e33          	add	t3,t1,a4
80009b72:	03fe0333          	mul	t1,t3,t6
80009b76:	03fe33b3          	mulhu	t2,t3,t6
80009b7a:	9f1a                	add	t5,t5,t1
80009b7c:	006f3733          	sltu	a4,t5,t1
80009b80:	97ba                	add	a5,a5,a4
80009b82:	979e                	add	a5,a5,t2
80009b84:	40fe0733          	sub	a4,t3,a5
80009b88:	03173333          	mulhu	t1,a4,a7
80009b8c:	03170733          	mul	a4,a4,a7
80009b90:	00e283b3          	add	t2,t0,a4
80009b94:	0053b7b3          	sltu	a5,t2,t0
80009b98:	989a                	add	a7,a7,t1
80009b9a:	00f88333          	add	t1,a7,a5
80009b9e:	00130893          	addi	a7,t1,1
80009ba2:	03f887b3          	mul	a5,a7,t6
80009ba6:	40f287b3          	sub	a5,t0,a5
80009baa:	00f3b733          	sltu	a4,t2,a5
80009bae:	40e00733          	neg	a4,a4
80009bb2:	01f772b3          	and	t0,a4,t6
80009bb6:	92be                	add	t0,t0,a5
80009bb8:	00f3e363          	bltu	t2,a5,80009bbe <__udivdi3+0x164>
80009bbc:	8346                	mv	t1,a7
80009bbe:	01f2b733          	sltu	a4,t0,t6
80009bc2:	00174713          	xori	a4,a4,1
80009bc6:	971a                	add	a4,a4,t1
80009bc8:	01075733          	srl	a4,a4,a6
80009bcc:	fff70793          	addi	a5,a4,-1
80009bd0:	00f73733          	sltu	a4,a4,a5
80009bd4:	177d                	addi	a4,a4,-1
80009bd6:	8ff9                	and	a5,a5,a4
80009bd8:	02f68833          	mul	a6,a3,a5
80009bdc:	02f638b3          	mulhu	a7,a2,a5
80009be0:	02f60733          	mul	a4,a2,a5
80009be4:	9846                	add	a6,a6,a7
80009be6:	41058833          	sub	a6,a1,a6
80009bea:	00e535b3          	sltu	a1,a0,a4
80009bee:	40b805b3          	sub	a1,a6,a1
80009bf2:	12d58163          	beq	a1,a3,80009d14 <__udivdi3+0x2ba>
80009bf6:	00d5b533          	sltu	a0,a1,a3
80009bfa:	a205                	j	80009d1a <__udivdi3+0x2c0>
80009bfc:	10070963          	beqz	a4,80009d0e <__udivdi3+0x2b4>
80009c00:	12c77463          	bgeu	a4,a2,80009d28 <__udivdi3+0x2ce>
80009c04:	01065693          	srli	a3,a2,0x10
80009c08:	00155893          	srli	a7,a0,0x1
80009c0c:	8000a837          	lui	a6,0x8000a
80009c10:	f4680813          	addi	a6,a6,-186 # 80009f46 <__SEGGER_RTL_Moeller_inverse_lut>
80009c14:	0016b693          	seqz	a3,a3
80009c18:	0692                	slli	a3,a3,0x4
80009c1a:	00d61733          	sll	a4,a2,a3
80009c1e:	01875793          	srli	a5,a4,0x18
80009c22:	0017b793          	seqz	a5,a5
80009c26:	078e                	slli	a5,a5,0x3
80009c28:	00f71733          	sll	a4,a4,a5
80009c2c:	8edd                	or	a3,a3,a5
80009c2e:	01c75793          	srli	a5,a4,0x1c
80009c32:	0017b793          	seqz	a5,a5
80009c36:	078a                	slli	a5,a5,0x2
80009c38:	00f71733          	sll	a4,a4,a5
80009c3c:	8edd                	or	a3,a3,a5
80009c3e:	01e75793          	srli	a5,a4,0x1e
80009c42:	0017b793          	seqz	a5,a5
80009c46:	0786                	slli	a5,a5,0x1
80009c48:	00f71733          	sll	a4,a4,a5
80009c4c:	8edd                	or	a3,a3,a5
80009c4e:	fff74713          	not	a4,a4
80009c52:	837d                	srli	a4,a4,0x1f
80009c54:	8ed9                	or	a3,a3,a4
80009c56:	00d59733          	sll	a4,a1,a3
80009c5a:	01f6c793          	xori	a5,a3,31
80009c5e:	00d512b3          	sll	t0,a0,a3
80009c62:	00d616b3          	sll	a3,a2,a3
80009c66:	00f8d633          	srl	a2,a7,a5
80009c6a:	0016f593          	andi	a1,a3,1
80009c6e:	00b6d793          	srli	a5,a3,0xb
80009c72:	0166d513          	srli	a0,a3,0x16
80009c76:	0506                	slli	a0,a0,0x1
80009c78:	9542                	add	a0,a0,a6
80009c7a:	c0055503          	lhu	a0,-1024(a0)
80009c7e:	0016d813          	srli	a6,a3,0x1
80009c82:	00c768b3          	or	a7,a4,a2
80009c86:	0785                	addi	a5,a5,1
80009c88:	02a50733          	mul	a4,a0,a0
80009c8c:	02f73733          	mulhu	a4,a4,a5
80009c90:	87b6                	mv	a5,a3
80009c92:	982e                	add	a6,a6,a1
80009c94:	40b005b3          	neg	a1,a1
80009c98:	0512                	slli	a0,a0,0x4
80009c9a:	fff74713          	not	a4,a4
80009c9e:	953a                	add	a0,a0,a4
80009ca0:	00155713          	srli	a4,a0,0x1
80009ca4:	8df9                	and	a1,a1,a4
80009ca6:	8736                	mv	a4,a3
80009ca8:	03050633          	mul	a2,a0,a6
80009cac:	8d91                	sub	a1,a1,a2
80009cae:	00f51613          	slli	a2,a0,0xf
80009cb2:	02b53533          	mulhu	a0,a0,a1
80009cb6:	8105                	srli	a0,a0,0x1
80009cb8:	9532                	add	a0,a0,a2
80009cba:	02d505b3          	mul	a1,a0,a3
80009cbe:	02d53633          	mulhu	a2,a0,a3
80009cc2:	97ae                	add	a5,a5,a1
80009cc4:	00b7b5b3          	sltu	a1,a5,a1
80009cc8:	972e                	add	a4,a4,a1
80009cca:	9732                	add	a4,a4,a2
80009ccc:	8d19                	sub	a0,a0,a4
80009cce:	031535b3          	mulhu	a1,a0,a7
80009cd2:	03150533          	mul	a0,a0,a7
80009cd6:	00a28733          	add	a4,t0,a0
80009cda:	00573533          	sltu	a0,a4,t0
80009cde:	95c6                	add	a1,a1,a7
80009ce0:	952e                	add	a0,a0,a1
80009ce2:	00150613          	addi	a2,a0,1
80009ce6:	02d605b3          	mul	a1,a2,a3
80009cea:	40b287b3          	sub	a5,t0,a1
80009cee:	00f735b3          	sltu	a1,a4,a5
80009cf2:	40b005b3          	neg	a1,a1
80009cf6:	8df5                	and	a1,a1,a3
80009cf8:	95be                	add	a1,a1,a5
80009cfa:	00f76363          	bltu	a4,a5,80009d00 <__udivdi3+0x2a6>
80009cfe:	8532                	mv	a0,a2
80009d00:	4701                	li	a4,0
80009d02:	00d5b5b3          	sltu	a1,a1,a3
80009d06:	0015c693          	xori	a3,a1,1
80009d0a:	96aa                	add	a3,a3,a0
80009d0c:	a819                	j	80009d22 <__udivdi3+0x2c8>
80009d0e:	02c556b3          	divu	a3,a0,a2
80009d12:	a801                	j	80009d22 <__udivdi3+0x2c8>
80009d14:	8d19                	sub	a0,a0,a4
80009d16:	00c53533          	sltu	a0,a0,a2
80009d1a:	4701                	li	a4,0
80009d1c:	00154693          	xori	a3,a0,1
80009d20:	96be                	add	a3,a3,a5
80009d22:	8536                	mv	a0,a3
80009d24:	85ba                	mv	a1,a4
80009d26:	8082                	ret
80009d28:	02c758b3          	divu	a7,a4,a2
80009d2c:	01065693          	srli	a3,a2,0x10
80009d30:	00155293          	srli	t0,a0,0x1
80009d34:	8000a837          	lui	a6,0x8000a
80009d38:	f4680813          	addi	a6,a6,-186 # 80009f46 <__SEGGER_RTL_Moeller_inverse_lut>
80009d3c:	0016b693          	seqz	a3,a3
80009d40:	02c885b3          	mul	a1,a7,a2
80009d44:	0692                	slli	a3,a3,0x4
80009d46:	8f0d                	sub	a4,a4,a1
80009d48:	00d617b3          	sll	a5,a2,a3
80009d4c:	0187d593          	srli	a1,a5,0x18
80009d50:	0015b593          	seqz	a1,a1
80009d54:	058e                	slli	a1,a1,0x3
80009d56:	00b797b3          	sll	a5,a5,a1
80009d5a:	8dd5                	or	a1,a1,a3
80009d5c:	01c7d693          	srli	a3,a5,0x1c
80009d60:	0016b693          	seqz	a3,a3
80009d64:	068a                	slli	a3,a3,0x2
80009d66:	00d797b3          	sll	a5,a5,a3
80009d6a:	8dd5                	or	a1,a1,a3
80009d6c:	01e7d693          	srli	a3,a5,0x1e
80009d70:	0016b693          	seqz	a3,a3
80009d74:	0686                	slli	a3,a3,0x1
80009d76:	00d797b3          	sll	a5,a5,a3
80009d7a:	8dd5                	or	a1,a1,a3
80009d7c:	fff7c693          	not	a3,a5
80009d80:	82fd                	srli	a3,a3,0x1f
80009d82:	8dd5                	or	a1,a1,a3
80009d84:	00b71733          	sll	a4,a4,a1
80009d88:	01f5c793          	xori	a5,a1,31
80009d8c:	00b51333          	sll	t1,a0,a1
80009d90:	00b61633          	sll	a2,a2,a1
80009d94:	00f2d5b3          	srl	a1,t0,a5
80009d98:	00167693          	andi	a3,a2,1
80009d9c:	00b65793          	srli	a5,a2,0xb
80009da0:	01665513          	srli	a0,a2,0x16
80009da4:	0506                	slli	a0,a0,0x1
80009da6:	9542                	add	a0,a0,a6
80009da8:	c0055503          	lhu	a0,-1024(a0)
80009dac:	00165813          	srli	a6,a2,0x1
80009db0:	00b762b3          	or	t0,a4,a1
80009db4:	0785                	addi	a5,a5,1
80009db6:	02a50733          	mul	a4,a0,a0
80009dba:	02f73733          	mulhu	a4,a4,a5
80009dbe:	87b2                	mv	a5,a2
80009dc0:	9836                	add	a6,a6,a3
80009dc2:	40d006b3          	neg	a3,a3
80009dc6:	0512                	slli	a0,a0,0x4
80009dc8:	fff74713          	not	a4,a4
80009dcc:	953a                	add	a0,a0,a4
80009dce:	00155713          	srli	a4,a0,0x1
80009dd2:	8ef9                	and	a3,a3,a4
80009dd4:	8732                	mv	a4,a2
80009dd6:	030505b3          	mul	a1,a0,a6
80009dda:	8e8d                	sub	a3,a3,a1
80009ddc:	00f51593          	slli	a1,a0,0xf
80009de0:	02d53533          	mulhu	a0,a0,a3
80009de4:	8105                	srli	a0,a0,0x1
80009de6:	952e                	add	a0,a0,a1
80009de8:	02c505b3          	mul	a1,a0,a2
80009dec:	02c536b3          	mulhu	a3,a0,a2
80009df0:	97ae                	add	a5,a5,a1
80009df2:	00b7b5b3          	sltu	a1,a5,a1
80009df6:	972e                	add	a4,a4,a1
80009df8:	9736                	add	a4,a4,a3
80009dfa:	8d19                	sub	a0,a0,a4
80009dfc:	025535b3          	mulhu	a1,a0,t0
80009e00:	02550533          	mul	a0,a0,t0
80009e04:	00a307b3          	add	a5,t1,a0
80009e08:	0067b533          	sltu	a0,a5,t1
80009e0c:	9596                	add	a1,a1,t0
80009e0e:	952e                	add	a0,a0,a1
80009e10:	00150713          	addi	a4,a0,1
80009e14:	02c705b3          	mul	a1,a4,a2
80009e18:	40b305b3          	sub	a1,t1,a1
80009e1c:	00b7b6b3          	sltu	a3,a5,a1
80009e20:	40d006b3          	neg	a3,a3
80009e24:	8ef1                	and	a3,a3,a2
80009e26:	96ae                	add	a3,a3,a1
80009e28:	00b7e363          	bltu	a5,a1,80009e2e <__udivdi3+0x3d4>
80009e2c:	853a                	mv	a0,a4
80009e2e:	00c6b5b3          	sltu	a1,a3,a2
80009e32:	0015c693          	xori	a3,a1,1
80009e36:	96aa                	add	a3,a3,a0
80009e38:	8746                	mv	a4,a7
80009e3a:	b5e5                	j	80009d22 <__udivdi3+0x2c8>
80009e3c:	01065793          	srli	a5,a2,0x10
80009e40:	02c5d733          	divu	a4,a1,a2
80009e44:	8edd                	or	a3,a3,a5
80009e46:	02c707b3          	mul	a5,a4,a2
80009e4a:	8d9d                	sub	a1,a1,a5
80009e4c:	e6a9                	bnez	a3,80009e96 <__udivdi3+0x43c>
80009e4e:	01055693          	srli	a3,a0,0x10
80009e52:	05c2                	slli	a1,a1,0x10
80009e54:	0542                	slli	a0,a0,0x10
80009e56:	8dd5                	or	a1,a1,a3
80009e58:	8141                	srli	a0,a0,0x10
80009e5a:	02c5d5b3          	divu	a1,a1,a2
80009e5e:	02c587b3          	mul	a5,a1,a2
80009e62:	8e9d                	sub	a3,a3,a5
80009e64:	06c2                	slli	a3,a3,0x10
80009e66:	8d55                	or	a0,a0,a3
80009e68:	02c556b3          	divu	a3,a0,a2
80009e6c:	05c2                	slli	a1,a1,0x10
80009e6e:	96ae                	add	a3,a3,a1
80009e70:	00b6b533          	sltu	a0,a3,a1
80009e74:	972a                	add	a4,a4,a0
80009e76:	b575                	j	80009d22 <__udivdi3+0x2c8>
80009e78:	468d                	li	a3,3
80009e7a:	06d60d63          	beq	a2,a3,80009ef4 <__udivdi3+0x49a>
80009e7e:	4681                	li	a3,0
80009e80:	4791                	li	a5,4
80009e82:	4701                	li	a4,0
80009e84:	e8f61fe3          	bne	a2,a5,80009d22 <__udivdi3+0x2c8>
80009e88:	8109                	srli	a0,a0,0x2
80009e8a:	01e59693          	slli	a3,a1,0x1e
80009e8e:	8ec9                	or	a3,a3,a0
80009e90:	0025d713          	srli	a4,a1,0x2
80009e94:	b579                	j	80009d22 <__udivdi3+0x2c8>
80009e96:	01855813          	srli	a6,a0,0x18
80009e9a:	05a2                	slli	a1,a1,0x8
80009e9c:	00851793          	slli	a5,a0,0x8
80009ea0:	01051693          	slli	a3,a0,0x10
80009ea4:	0ff57893          	zext.b	a7,a0
80009ea8:	0105e5b3          	or	a1,a1,a6
80009eac:	83e1                	srli	a5,a5,0x18
80009eae:	0186d813          	srli	a6,a3,0x18
80009eb2:	02c5d533          	divu	a0,a1,a2
80009eb6:	02c506b3          	mul	a3,a0,a2
80009eba:	0562                	slli	a0,a0,0x18
80009ebc:	8d95                	sub	a1,a1,a3
80009ebe:	05a2                	slli	a1,a1,0x8
80009ec0:	8ddd                	or	a1,a1,a5
80009ec2:	02c5d6b3          	divu	a3,a1,a2
80009ec6:	02c687b3          	mul	a5,a3,a2
80009eca:	06c2                	slli	a3,a3,0x10
80009ecc:	8d9d                	sub	a1,a1,a5
80009ece:	9536                	add	a0,a0,a3
80009ed0:	05a2                	slli	a1,a1,0x8
80009ed2:	0105e5b3          	or	a1,a1,a6
80009ed6:	02c5d6b3          	divu	a3,a1,a2
80009eda:	02c687b3          	mul	a5,a3,a2
80009ede:	06a2                	slli	a3,a3,0x8
80009ee0:	8d9d                	sub	a1,a1,a5
80009ee2:	05a2                	slli	a1,a1,0x8
80009ee4:	0115e5b3          	or	a1,a1,a7
80009ee8:	02c5d5b3          	divu	a1,a1,a2
80009eec:	9536                	add	a0,a0,a3
80009eee:	00b506b3          	add	a3,a0,a1
80009ef2:	bd05                	j	80009d22 <__udivdi3+0x2c8>
80009ef4:	555555b7          	lui	a1,0x55555
80009ef8:	55558593          	addi	a1,a1,1365 # 55555555 <_extram_size+0x53555555>
80009efc:	02a5b633          	mulhu	a2,a1,a0
80009f00:	02a58533          	mul	a0,a1,a0
80009f04:	02e5b6b3          	mulhu	a3,a1,a4
80009f08:	02e585b3          	mul	a1,a1,a4
80009f0c:	962e                	add	a2,a2,a1
80009f0e:	00b635b3          	sltu	a1,a2,a1
80009f12:	9532                	add	a0,a0,a2
80009f14:	95b6                	add	a1,a1,a3
80009f16:	00c536b3          	sltu	a3,a0,a2
80009f1a:	96ae                	add	a3,a3,a1
80009f1c:	00d60733          	add	a4,a2,a3
80009f20:	9536                	add	a0,a0,a3
80009f22:	00c73633          	sltu	a2,a4,a2
80009f26:	00d536b3          	sltu	a3,a0,a3
80009f2a:	0505                	addi	a0,a0,1
80009f2c:	95b2                	add	a1,a1,a2
80009f2e:	00d70633          	add	a2,a4,a3
80009f32:	00153693          	seqz	a3,a0
80009f36:	00e63533          	sltu	a0,a2,a4
80009f3a:	96b2                	add	a3,a3,a2
80009f3c:	952e                	add	a0,a0,a1
80009f3e:	00c6b733          	sltu	a4,a3,a2
80009f42:	972a                	add	a4,a4,a0
80009f44:	bbf9                	j	80009d22 <__udivdi3+0x2c8>

Disassembly of section .text.libc.memset:

8000a346 <memset>:
8000a346:	872a                	mv	a4,a0
8000a348:	c22d                	beqz	a2,8000a3aa <.Lmemset_memset_end>

8000a34a <.Lmemset_unaligned_byte_set_loop>:
8000a34a:	01e51693          	slli	a3,a0,0x1e
8000a34e:	c699                	beqz	a3,8000a35c <.Lmemset_fast_set>
8000a350:	00b50023          	sb	a1,0(a0)
8000a354:	0505                	addi	a0,a0,1
8000a356:	167d                	addi	a2,a2,-1 # ff7fffff <__AHB_SRAM_segment_end__+0xf5f7fff>
8000a358:	fa6d                	bnez	a2,8000a34a <.Lmemset_unaligned_byte_set_loop>
8000a35a:	a881                	j	8000a3aa <.Lmemset_memset_end>

8000a35c <.Lmemset_fast_set>:
8000a35c:	0ff5f593          	zext.b	a1,a1
8000a360:	00859693          	slli	a3,a1,0x8
8000a364:	8dd5                	or	a1,a1,a3
8000a366:	01059693          	slli	a3,a1,0x10
8000a36a:	8dd5                	or	a1,a1,a3
8000a36c:	02000693          	li	a3,32
8000a370:	00d66f63          	bltu	a2,a3,8000a38e <.Lmemset_word_set>

8000a374 <.Lmemset_fast_set_loop>:
8000a374:	c10c                	sw	a1,0(a0)
8000a376:	c14c                	sw	a1,4(a0)
8000a378:	c50c                	sw	a1,8(a0)
8000a37a:	c54c                	sw	a1,12(a0)
8000a37c:	c90c                	sw	a1,16(a0)
8000a37e:	c94c                	sw	a1,20(a0)
8000a380:	cd0c                	sw	a1,24(a0)
8000a382:	cd4c                	sw	a1,28(a0)
8000a384:	9536                	add	a0,a0,a3
8000a386:	8e15                	sub	a2,a2,a3
8000a388:	fed676e3          	bgeu	a2,a3,8000a374 <.Lmemset_fast_set_loop>
8000a38c:	ce19                	beqz	a2,8000a3aa <.Lmemset_memset_end>

8000a38e <.Lmemset_word_set>:
8000a38e:	4691                	li	a3,4
8000a390:	00d66863          	bltu	a2,a3,8000a3a0 <.Lmemset_byte_set_loop>

8000a394 <.Lmemset_word_set_loop>:
8000a394:	c10c                	sw	a1,0(a0)
8000a396:	9536                	add	a0,a0,a3
8000a398:	8e15                	sub	a2,a2,a3
8000a39a:	fed67de3          	bgeu	a2,a3,8000a394 <.Lmemset_word_set_loop>
8000a39e:	c611                	beqz	a2,8000a3aa <.Lmemset_memset_end>

8000a3a0 <.Lmemset_byte_set_loop>:
8000a3a0:	00b50023          	sb	a1,0(a0)
8000a3a4:	0505                	addi	a0,a0,1
8000a3a6:	167d                	addi	a2,a2,-1
8000a3a8:	fe65                	bnez	a2,8000a3a0 <.Lmemset_byte_set_loop>

8000a3aa <.Lmemset_memset_end>:
8000a3aa:	853a                	mv	a0,a4
8000a3ac:	8082                	ret

Disassembly of section .text.libc.strlen:

8000a3ae <strlen>:
8000a3ae:	85aa                	mv	a1,a0
8000a3b0:	00357693          	andi	a3,a0,3
8000a3b4:	c29d                	beqz	a3,8000a3da <.Lstrlen_aligned>
8000a3b6:	00054603          	lbu	a2,0(a0)
8000a3ba:	ce21                	beqz	a2,8000a412 <.Lstrlen_done>
8000a3bc:	0505                	addi	a0,a0,1
8000a3be:	00357693          	andi	a3,a0,3
8000a3c2:	ce81                	beqz	a3,8000a3da <.Lstrlen_aligned>
8000a3c4:	00054603          	lbu	a2,0(a0)
8000a3c8:	c629                	beqz	a2,8000a412 <.Lstrlen_done>
8000a3ca:	0505                	addi	a0,a0,1
8000a3cc:	00357693          	andi	a3,a0,3
8000a3d0:	c689                	beqz	a3,8000a3da <.Lstrlen_aligned>
8000a3d2:	00054603          	lbu	a2,0(a0)
8000a3d6:	ce15                	beqz	a2,8000a412 <.Lstrlen_done>
8000a3d8:	0505                	addi	a0,a0,1

8000a3da <.Lstrlen_aligned>:
8000a3da:	01010637          	lui	a2,0x1010
8000a3de:	10160613          	addi	a2,a2,257 # 1010101 <_flash_size+0x10101>
8000a3e2:	00761693          	slli	a3,a2,0x7

8000a3e6 <.Lstrlen_wordstrlen>:
8000a3e6:	4118                	lw	a4,0(a0)
8000a3e8:	0511                	addi	a0,a0,4
8000a3ea:	40c707b3          	sub	a5,a4,a2
8000a3ee:	fff74713          	not	a4,a4
8000a3f2:	8ff9                	and	a5,a5,a4
8000a3f4:	8ff5                	and	a5,a5,a3
8000a3f6:	dbe5                	beqz	a5,8000a3e6 <.Lstrlen_wordstrlen>
8000a3f8:	1571                	addi	a0,a0,-4
8000a3fa:	01879713          	slli	a4,a5,0x18
8000a3fe:	eb11                	bnez	a4,8000a412 <.Lstrlen_done>
8000a400:	0505                	addi	a0,a0,1
8000a402:	01079713          	slli	a4,a5,0x10
8000a406:	e711                	bnez	a4,8000a412 <.Lstrlen_done>
8000a408:	0505                	addi	a0,a0,1
8000a40a:	00879713          	slli	a4,a5,0x8
8000a40e:	e311                	bnez	a4,8000a412 <.Lstrlen_done>
8000a410:	0505                	addi	a0,a0,1

8000a412 <.Lstrlen_done>:
8000a412:	8d0d                	sub	a0,a0,a1
8000a414:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_current_locale:

8000a416 <__SEGGER_RTL_current_locale>:
8000a416:	00000537          	lui	a0,0x0
8000a41a:	00450533          	add	a0,a0,tp
8000a41e:	00052503          	lw	a0,0(a0) # 0 <__AHB_SRAM_segment_used_size__>
8000a422:	e519                	bnez	a0,8000a430 <__SEGGER_RTL_current_locale+0x1a>
8000a424:	00000537          	lui	a0,0x0
8000a428:	00450533          	add	a0,a0,tp
8000a42c:	00450513          	addi	a0,a0,4 # 4 <__AHB_SRAM_segment_used_size__+0x4>
8000a430:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_mbtowc:

8000a432 <__SEGGER_RTL_ascii_mbtowc>:
8000a432:	4701                	li	a4,0
8000a434:	c19d                	beqz	a1,8000a45a <__SEGGER_RTL_ascii_mbtowc+0x28>
8000a436:	c215                	beqz	a2,8000a45a <__SEGGER_RTL_ascii_mbtowc+0x28>
8000a438:	0005c603          	lbu	a2,0(a1)
8000a43c:	01861593          	slli	a1,a2,0x18
8000a440:	0005cc63          	bltz	a1,8000a458 <__SEGGER_RTL_ascii_mbtowc+0x26>
8000a444:	85e1                	srai	a1,a1,0x18
8000a446:	c111                	beqz	a0,8000a44a <__SEGGER_RTL_ascii_mbtowc+0x18>
8000a448:	c110                	sw	a2,0(a0)
8000a44a:	0006a023          	sw	zero,0(a3) # 800000 <__DLM_segment_end__+0x5c0000>
8000a44e:	0006a223          	sw	zero,4(a3)
8000a452:	00b03733          	snez	a4,a1
8000a456:	a011                	j	8000a45a <__SEGGER_RTL_ascii_mbtowc+0x28>
8000a458:	5779                	li	a4,-2
8000a45a:	853a                	mv	a0,a4
8000a45c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_wctomb:

8000a45e <__SEGGER_RTL_ascii_wctomb>:
8000a45e:	07f00613          	li	a2,127
8000a462:	00b67463          	bgeu	a2,a1,8000a46a <__SEGGER_RTL_ascii_wctomb+0xc>
8000a466:	5579                	li	a0,-2
8000a468:	8082                	ret
8000a46a:	00b50023          	sb	a1,0(a0)
8000a46e:	4505                	li	a0,1
8000a470:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_isctype:

8000a472 <__SEGGER_RTL_ascii_isctype>:
8000a472:	07f00613          	li	a2,127
8000a476:	02a66263          	bltu	a2,a0,8000a49a <__SEGGER_RTL_ascii_isctype+0x28>
8000a47a:	8000a637          	lui	a2,0x8000a
8000a47e:	63460613          	addi	a2,a2,1588 # 8000a634 <__SEGGER_RTL_ascii_ctype_map>
8000a482:	9532                	add	a0,a0,a2
8000a484:	8000a637          	lui	a2,0x8000a
8000a488:	5e960613          	addi	a2,a2,1513 # 8000a5e9 <__SEGGER_RTL_ascii_ctype_mask>
8000a48c:	95b2                	add	a1,a1,a2
8000a48e:	00054503          	lbu	a0,0(a0)
8000a492:	0005c583          	lbu	a1,0(a1)
8000a496:	8d6d                	and	a0,a0,a1
8000a498:	8082                	ret
8000a49a:	4501                	li	a0,0
8000a49c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_iswctype:

8000a49e <__SEGGER_RTL_ascii_iswctype>:
8000a49e:	07f00613          	li	a2,127
8000a4a2:	02a66263          	bltu	a2,a0,8000a4c6 <__SEGGER_RTL_ascii_iswctype+0x28>
8000a4a6:	8000a637          	lui	a2,0x8000a
8000a4aa:	63460613          	addi	a2,a2,1588 # 8000a634 <__SEGGER_RTL_ascii_ctype_map>
8000a4ae:	9532                	add	a0,a0,a2
8000a4b0:	8000a637          	lui	a2,0x8000a
8000a4b4:	5e960613          	addi	a2,a2,1513 # 8000a5e9 <__SEGGER_RTL_ascii_ctype_mask>
8000a4b8:	95b2                	add	a1,a1,a2
8000a4ba:	00054503          	lbu	a0,0(a0)
8000a4be:	0005c583          	lbu	a1,0(a1)
8000a4c2:	8d6d                	and	a0,a0,a1
8000a4c4:	8082                	ret
8000a4c6:	4501                	li	a0,0
8000a4c8:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_zero:

8000afd8 <__SEGGER_init_zero>:
8000afd8:	4008                	lw	a0,0(s0)
8000afda:	404c                	lw	a1,4(s0)
8000afdc:	0421                	addi	s0,s0,8
8000afde:	c591                	beqz	a1,8000afea <.L__SEGGER_init_zero_Done>

8000afe0 <.L__SEGGER_init_zero_Loop>:
8000afe0:	00050023          	sb	zero,0(a0)
8000afe4:	0505                	addi	a0,a0,1
8000afe6:	15fd                	addi	a1,a1,-1
8000afe8:	fde5                	bnez	a1,8000afe0 <.L__SEGGER_init_zero_Loop>

8000afea <.L__SEGGER_init_zero_Done>:
8000afea:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_copy:

8000afec <__SEGGER_init_copy>:
8000afec:	4008                	lw	a0,0(s0)
8000afee:	404c                	lw	a1,4(s0)
8000aff0:	4410                	lw	a2,8(s0)
8000aff2:	0431                	addi	s0,s0,12
8000aff4:	ca09                	beqz	a2,8000b006 <.L__SEGGER_init_copy_Done>

8000aff6 <.L__SEGGER_init_copy_Loop>:
8000aff6:	00058683          	lb	a3,0(a1)
8000affa:	00d50023          	sb	a3,0(a0)
8000affe:	0505                	addi	a0,a0,1
8000b000:	0585                	addi	a1,a1,1
8000b002:	167d                	addi	a2,a2,-1
8000b004:	fa6d                	bnez	a2,8000aff6 <.L__SEGGER_init_copy_Loop>

8000b006 <.L__SEGGER_init_copy_Done>:
8000b006:	8082                	ret
