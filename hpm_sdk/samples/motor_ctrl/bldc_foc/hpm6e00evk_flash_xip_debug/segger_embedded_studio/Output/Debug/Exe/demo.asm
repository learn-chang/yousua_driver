
Output/Debug/Exe/demo.elf:     file format elf32-littleriscv


Disassembly of section .init._start:

80003000 <_start>:
#define L(label) .L_start_##label

START_FUNC _start
        .option push
        .option norelax
        lui     gp,     %hi(__global_pointer$)
80003000:	012011b7          	lui	gp,0x1201
        addi    gp, gp, %lo(__global_pointer$)
80003004:	80018193          	addi	gp,gp,-2048 # 1200800 <__global_pointer$>
        lui     tp,     %hi(__thread_pointer$)
80003008:	01200237          	lui	tp,0x1200
        addi    tp, tp, %lo(__thread_pointer$)
8000300c:	0c820213          	addi	tp,tp,200 # 12000c8 <__SEGGER_RTL_locale_ptr>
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
8000302a:	1f3010ef          	jal	80004a1c <l1c_ic_enable>
#endif
#ifdef CONFIG_NOT_ENABLE_DCACHE
        call    l1c_dc_invalidate_all
        call    l1c_dc_disable
#else
        call    l1c_dc_enable
8000302e:	1bb010ef          	jal	800049e8 <l1c_dc_enable>
        call    l1c_dc_invalidate_all
80003032:	407040ef          	jal	80007c38 <l1c_dc_invalidate_all>

#ifndef __NO_SYSTEM_INIT
        //
        // Call _init
        //
        call    _init
80003036:	744040ef          	jal	8000777a <_init>

8000303a <.Lpcrel_hi0>:
        // Call linker init functions which in turn performs the following:
        // * Perform segment init
        // * Perform heap init (if used)
        // * Call constructors of global Objects (if any exist)
        //
        la      s0, __SEGGER_init_table__       // Set table pointer to start of initialization table
8000303a:	8000a437          	lui	s0,0x8000a
8000303e:	61c40413          	addi	s0,s0,1564 # 8000a61c <__SEGGER_RTL_ascii_ctype_map+0x80>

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
8000304a:	3f0010ef          	jal	8000443a <_clean_up>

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
8000305e:	706040ef          	jal	80007764 <reset_handler>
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
8000306a:	6fa040ef          	jal	80007764 <reset_handler>
        tail    exit
8000306e:	bfdd                	j	80003064 <exit>

Disassembly of section .text.core_local_mem_to_sys_address:

8000350a <core_local_mem_to_sys_address>:
#define HPM_CORE0 (0U)
#define HPM_CORE1 (1U)

/* map core local memory(DLM/ILM) to system address */
static inline uint32_t core_local_mem_to_sys_address(uint8_t core_id, uint32_t addr)
{
8000350a:	1141                	addi	sp,sp,-16
8000350c:	87aa                	mv	a5,a0
8000350e:	c42e                	sw	a1,8(sp)
80003510:	00f107a3          	sb	a5,15(sp)
    (void) core_id;
    return addr;
80003514:	47a2                	lw	a5,8(sp)
}
80003516:	853e                	mv	a0,a5
80003518:	0141                	addi	sp,sp,16
8000351a:	8082                	ret

Disassembly of section .text.trgm_output_config:

80003aac <trgm_output_config>:
 * @param[in] ptr TRGM base address
 * @param[in] output Target output
 * @param[in] config Pointer to output configuration
 */
static inline void trgm_output_config(TRGM_Type *ptr, uint8_t output, trgm_output_t *config)
{
80003aac:	1141                	addi	sp,sp,-16
80003aae:	c62a                	sw	a0,12(sp)
80003ab0:	87ae                	mv	a5,a1
80003ab2:	c232                	sw	a2,4(sp)
80003ab4:	00f105a3          	sb	a5,11(sp)
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003ab8:	4792                	lw	a5,4(sp)
80003aba:	0087c783          	lbu	a5,8(a5)
80003abe:	86be                	mv	a3,a5
                        | (config->type & TRGM_TRGOCFG_FEDG2PEN_MASK)
80003ac0:	4792                	lw	a5,4(sp)
80003ac2:	43d8                	lw	a4,4(a5)
80003ac4:	000207b7          	lui	a5,0x20
80003ac8:	8ff9                	and	a5,a5,a4
80003aca:	00f6e733          	or	a4,a3,a5
                        | (config->type & TRGM_TRGOCFG_REDG2PEN_MASK)
80003ace:	4792                	lw	a5,4(sp)
80003ad0:	43d4                	lw	a3,4(a5)
80003ad2:	67c1                	lui	a5,0x10
80003ad4:	8ff5                	and	a5,a5,a3
80003ad6:	00f766b3          	or	a3,a4,a5
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003ada:	4792                	lw	a5,4(sp)
80003adc:	0007c783          	lbu	a5,0(a5) # 10000 <__FLASH_segment_used_size__+0x7fb8>
80003ae0:	01279713          	slli	a4,a5,0x12
80003ae4:	000407b7          	lui	a5,0x40
80003ae8:	8f7d                	and	a4,a4,a5
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003aea:	00b14783          	lbu	a5,11(sp)
                        | TRGM_TRGOCFG_OUTINV_SET(config->invert);
80003aee:	8f55                	or	a4,a4,a3
    ptr->TRGOCFG[output] = TRGM_TRGOCFG_TRIGOSEL_SET(config->input)
80003af0:	46b2                	lw	a3,12(sp)
80003af2:	40078793          	addi	a5,a5,1024 # 40400 <__DLM_segment_size__+0x400>
80003af6:	078a                	slli	a5,a5,0x2
80003af8:	97b6                	add	a5,a5,a3
80003afa:	c398                	sw	a4,0(a5)
}
80003afc:	0001                	nop
80003afe:	0141                	addi	sp,sp,16
80003b00:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

80003b02 <pwmv2_shadow_register_unlock>:
 * @brief unlock all shadow register
 *
 * @param[in] pwm_x PWM base address, HPM_PWMx(x=0..n)
 */
static inline void pwmv2_shadow_register_unlock(PWMV2_Type *pwm_x)
{
80003b02:	1141                	addi	sp,sp,-16
80003b04:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
80003b06:	47b2                	lw	a5,12(sp)
80003b08:	b0382737          	lui	a4,0xb0382
80003b0c:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
80003b10:	c398                	sw	a4,0(a5)
}
80003b12:	0001                	nop
80003b14:	0141                	addi	sp,sp,16
80003b16:	8082                	ret

Disassembly of section .text.pwmv2_set_trigout_cmp_index:

80003b18 <pwmv2_set_trigout_cmp_index>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param trigmux_chn @ref pwm_channel_t
 * @param cmp_index cmp index
 */
static inline void pwmv2_set_trigout_cmp_index(PWMV2_Type *pwm_x, pwm_channel_t trigmux_chn, uint8_t cmp_index)
{
80003b18:	1141                	addi	sp,sp,-16
80003b1a:	c62a                	sw	a0,12(sp)
80003b1c:	87ae                	mv	a5,a1
80003b1e:	8732                	mv	a4,a2
80003b20:	00f105a3          	sb	a5,11(sp)
80003b24:	87ba                	mv	a5,a4
80003b26:	00f10523          	sb	a5,10(sp)
    pwm_x->TRIGGER_CFG[trigmux_chn] = (pwm_x->TRIGGER_CFG[trigmux_chn] & ~PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_MASK) | PWMV2_TRIGGER_CFG_TRIGGER_OUT_SEL_SET(cmp_index);
80003b2a:	00b14783          	lbu	a5,11(sp)
80003b2e:	4732                	lw	a4,12(sp)
80003b30:	06078793          	addi	a5,a5,96
80003b34:	078a                	slli	a5,a5,0x2
80003b36:	97ba                	add	a5,a5,a4
80003b38:	439c                	lw	a5,0(a5)
80003b3a:	fe07f693          	andi	a3,a5,-32
80003b3e:	00a14783          	lbu	a5,10(sp)
80003b42:	01f7f713          	andi	a4,a5,31
80003b46:	00b14783          	lbu	a5,11(sp)
80003b4a:	8f55                	or	a4,a4,a3
80003b4c:	46b2                	lw	a3,12(sp)
80003b4e:	06078793          	addi	a5,a5,96
80003b52:	078a                	slli	a5,a5,0x2
80003b54:	97b6                	add	a5,a5,a3
80003b56:	c398                	sw	a4,0(a5)
}
80003b58:	0001                	nop
80003b5a:	0141                	addi	sp,sp,16
80003b5c:	8082                	ret

Disassembly of section .text.pwmv2_disable_software_force:

80003b5e <pwmv2_disable_software_force>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param chn @ref pwm_channel_t
 */
static inline void pwmv2_disable_software_force(PWMV2_Type *pwm_x, pwm_channel_t chn)
{
80003b5e:	1141                	addi	sp,sp,-16
80003b60:	c62a                	sw	a0,12(sp)
80003b62:	87ae                	mv	a5,a1
80003b64:	00f105a3          	sb	a5,11(sp)
    pwm_x->GLB_CTRL &= ~(PWMV2_GLB_CTRL_SW_FORCE_SET((1 << chn)));
80003b68:	47b2                	lw	a5,12(sp)
80003b6a:	1f07a703          	lw	a4,496(a5)
80003b6e:	00b14783          	lbu	a5,11(sp)
80003b72:	4685                	li	a3,1
80003b74:	00f697b3          	sll	a5,a3,a5
80003b78:	01079693          	slli	a3,a5,0x10
80003b7c:	00ff07b7          	lui	a5,0xff0
80003b80:	8ff5                	and	a5,a5,a3
80003b82:	fff7c793          	not	a5,a5
80003b86:	8f7d                	and	a4,a4,a5
80003b88:	47b2                	lw	a5,12(sp)
80003b8a:	1ee7a823          	sw	a4,496(a5) # ff01f0 <__DLM_segment_end__+0xdb01f0>
}
80003b8e:	0001                	nop
80003b90:	0141                	addi	sp,sp,16
80003b92:	8082                	ret

Disassembly of section .text.pwmv2_counter_select_data_offset_from_shadow_value:

80003b94 <pwmv2_counter_select_data_offset_from_shadow_value>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 * @param index shadow index
 */
static inline void pwmv2_counter_select_data_offset_from_shadow_value(PWMV2_Type *pwm_x, pwm_counter_t counter, uint8_t index)
{
80003b94:	1141                	addi	sp,sp,-16
80003b96:	c62a                	sw	a0,12(sp)
80003b98:	87ae                	mv	a5,a1
80003b9a:	8732                	mv	a4,a2
80003b9c:	00f105a3          	sb	a5,11(sp)
80003ba0:	87ba                	mv	a5,a4
80003ba2:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG1 = (pwm_x->CNT[counter].CFG1 & ~PWMV2_CNT_CFG1_CNT_IN_OFF_MASK) | PWMV2_CNT_CFG1_CNT_IN_OFF_SET(index);
80003ba6:	00b14783          	lbu	a5,11(sp)
80003baa:	4732                	lw	a4,12(sp)
80003bac:	05078793          	addi	a5,a5,80
80003bb0:	0792                	slli	a5,a5,0x4
80003bb2:	97ba                	add	a5,a5,a4
80003bb4:	43dc                	lw	a5,4(a5)
80003bb6:	fe07f693          	andi	a3,a5,-32
80003bba:	00a14783          	lbu	a5,10(sp)
80003bbe:	01f7f713          	andi	a4,a5,31
80003bc2:	00b14783          	lbu	a5,11(sp)
80003bc6:	8f55                	or	a4,a4,a3
80003bc8:	46b2                	lw	a3,12(sp)
80003bca:	05078793          	addi	a5,a5,80
80003bce:	0792                	slli	a5,a5,0x4
80003bd0:	97b6                	add	a5,a5,a3
80003bd2:	c3d8                	sw	a4,4(a5)
}
80003bd4:	0001                	nop
80003bd6:	0141                	addi	sp,sp,16
80003bd8:	8082                	ret

Disassembly of section .text.pwmv2_counter_burst_disable:

80003bda <pwmv2_counter_burst_disable>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_counter_burst_disable(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003bda:	1141                	addi	sp,sp,-16
80003bdc:	c62a                	sw	a0,12(sp)
80003bde:	87ae                	mv	a5,a1
80003be0:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT[counter].CFG3 |= PWMV2_CNT_CFG3_CNT_BURST_MASK;
80003be4:	00b14783          	lbu	a5,11(sp)
80003be8:	4732                	lw	a4,12(sp)
80003bea:	05078793          	addi	a5,a5,80
80003bee:	0792                	slli	a5,a5,0x4
80003bf0:	97ba                	add	a5,a5,a4
80003bf2:	47d4                	lw	a3,12(a5)
80003bf4:	00b14783          	lbu	a5,11(sp)
80003bf8:	6741                	lui	a4,0x10
80003bfa:	177d                	addi	a4,a4,-1 # ffff <__FLASH_segment_used_size__+0x7fb7>
80003bfc:	8f55                	or	a4,a4,a3
80003bfe:	46b2                	lw	a3,12(sp)
80003c00:	05078793          	addi	a5,a5,80
80003c04:	0792                	slli	a5,a5,0x4
80003c06:	97b6                	add	a5,a5,a3
80003c08:	c7d8                	sw	a4,12(a5)
}
80003c0a:	0001                	nop
80003c0c:	0141                	addi	sp,sp,16
80003c0e:	8082                	ret

Disassembly of section .text.pwmv2_disable_counter:

80003c10 <pwmv2_disable_counter>:
 *
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param counter @ref pwm_counter_t
 */
static inline void pwmv2_disable_counter(PWMV2_Type *pwm_x, pwm_counter_t counter)
{
80003c10:	1141                	addi	sp,sp,-16
80003c12:	c62a                	sw	a0,12(sp)
80003c14:	87ae                	mv	a5,a1
80003c16:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET((1 << counter));
80003c1a:	47b2                	lw	a5,12(sp)
80003c1c:	5407a703          	lw	a4,1344(a5)
80003c20:	00b14783          	lbu	a5,11(sp)
80003c24:	4685                	li	a3,1
80003c26:	00f697b3          	sll	a5,a3,a5
80003c2a:	8bbd                	andi	a5,a5,15
80003c2c:	fff7c793          	not	a5,a5
80003c30:	8f7d                	and	a4,a4,a5
80003c32:	47b2                	lw	a5,12(sp)
80003c34:	54e7a023          	sw	a4,1344(a5)
}
80003c38:	0001                	nop
80003c3a:	0141                	addi	sp,sp,16
80003c3c:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

80003c3e <pwmv2_select_cmp_source>:
 * @param cmp_index cmp index
 * @param cmp_sel @ref pwm_cmp_source_t
 * @param index source index
 */
static inline void pwmv2_select_cmp_source(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_cmp_source_t cmp_sel, uint8_t index)
{
80003c3e:	1141                	addi	sp,sp,-16
80003c40:	c62a                	sw	a0,12(sp)
80003c42:	87ae                	mv	a5,a1
80003c44:	8736                	mv	a4,a3
80003c46:	00f105a3          	sb	a5,11(sp)
80003c4a:	87b2                	mv	a5,a2
80003c4c:	00f10523          	sb	a5,10(sp)
80003c50:	87ba                	mv	a5,a4
80003c52:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
80003c56:	00b14783          	lbu	a5,11(sp)
80003c5a:	4732                	lw	a4,12(sp)
80003c5c:	08078793          	addi	a5,a5,128
80003c60:	0792                	slli	a5,a5,0x4
80003c62:	97ba                	add	a5,a5,a4
80003c64:	4398                	lw	a4,0(a5)
80003c66:	ffc107b7          	lui	a5,0xffc10
80003c6a:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
80003c6c:	00f776b3          	and	a3,a4,a5
80003c70:	00a14703          	lbu	a4,10(sp)
80003c74:	00914783          	lbu	a5,9(sp)
80003c78:	97ba                	add	a5,a5,a4
80003c7a:	01079713          	slli	a4,a5,0x10
80003c7e:	003f07b7          	lui	a5,0x3f0
80003c82:	8f7d                	and	a4,a4,a5
80003c84:	00b14783          	lbu	a5,11(sp)
80003c88:	8f55                	or	a4,a4,a3
80003c8a:	46b2                	lw	a3,12(sp)
80003c8c:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
80003c90:	0792                	slli	a5,a5,0x4
80003c92:	97b6                	add	a5,a5,a3
80003c94:	c398                	sw	a4,0(a5)
}
80003c96:	0001                	nop
80003c98:	0141                	addi	sp,sp,16
80003c9a:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80003c9c <pwmv2_cmp_select_counter>:
 * @param pwm_x PWM base address, HPM_PWMx(x=0..n)
 * @param cmp_index cmp index
 * @param counter_index @ref pwm_counter_t
 */
static inline void pwmv2_cmp_select_counter(PWMV2_Type *pwm_x, uint8_t cmp_index, pwm_counter_t counter_index)
{
80003c9c:	1141                	addi	sp,sp,-16
80003c9e:	c62a                	sw	a0,12(sp)
80003ca0:	87ae                	mv	a5,a1
80003ca2:	8732                	mv	a4,a2
80003ca4:	00f105a3          	sb	a5,11(sp)
80003ca8:	87ba                	mv	a5,a4
80003caa:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80003cae:	00b14703          	lbu	a4,11(sp)
80003cb2:	47bd                	li	a5,15
80003cb4:	02e7fc63          	bgeu	a5,a4,80003cec <.L21>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80003cb8:	00b14783          	lbu	a5,11(sp)
80003cbc:	4732                	lw	a4,12(sp)
80003cbe:	08078793          	addi	a5,a5,128
80003cc2:	0792                	slli	a5,a5,0x4
80003cc4:	97ba                	add	a5,a5,a4
80003cc6:	4398                	lw	a4,0(a5)
80003cc8:	77d1                	lui	a5,0xffff4
80003cca:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80003ccc:	00f776b3          	and	a3,a4,a5
80003cd0:	00a14783          	lbu	a5,10(sp)
80003cd4:	07ba                	slli	a5,a5,0xe
80003cd6:	0807c733          	zext.h	a4,a5
80003cda:	00b14783          	lbu	a5,11(sp)
80003cde:	8f55                	or	a4,a4,a3
80003ce0:	46b2                	lw	a3,12(sp)
80003ce2:	08078793          	addi	a5,a5,128
80003ce6:	0792                	slli	a5,a5,0x4
80003ce8:	97b6                	add	a5,a5,a3
80003cea:	c398                	sw	a4,0(a5)

80003cec <.L21>:
    }
}
80003cec:	0001                	nop
80003cee:	0141                	addi	sp,sp,16
80003cf0:	8082                	ret

Disassembly of section .text.adc16_init_pmt_dma:

80003cf2 <adc16_init_pmt_dma>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] addr A start address of DMA write operation.
 */
static inline void adc16_init_pmt_dma(ADC16_Type *ptr, uint32_t addr)
{
80003cf2:	1141                	addi	sp,sp,-16
80003cf4:	c62a                	sw	a0,12(sp)
80003cf6:	c42e                	sw	a1,8(sp)
    ptr->TRG_DMA_ADDR = addr & ADC16_TRG_DMA_ADDR_TRG_DMA_ADDR_MASK;
80003cf8:	47a2                	lw	a5,8(sp)
80003cfa:	ffc7f713          	andi	a4,a5,-4
80003cfe:	47b2                	lw	a5,12(sp)
80003d00:	db98                	sw	a4,48(a5)
}
80003d02:	0001                	nop
80003d04:	0141                	addi	sp,sp,16
80003d06:	8082                	ret

Disassembly of section .text.hpm_adc_get_status_flags:

80003d08 <hpm_adc_get_status_flags>:
 * This function gets all ADC status flags.
 * @param[in] ptr An ADC peripheral base address.
 * @retval Status The ADC interrupt status flags.
 */
static inline uint32_t hpm_adc_get_status_flags(adc_type *ptr)
{
80003d08:	1101                	addi	sp,sp,-32
80003d0a:	ce06                	sw	ra,28(sp)
80003d0c:	c62a                	sw	a0,12(sp)
    if (ptr->module == adc_module_adc12) {
80003d0e:	47b2                	lw	a5,12(sp)
80003d10:	0007c703          	lbu	a4,0(a5)
80003d14:	4785                	li	a5,1
80003d16:	00f71463          	bne	a4,a5,80003d1e <.L49>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        return adc12_get_status_flags(ptr->adc_base.adc12);
#else
        return status_invalid_argument;
80003d1a:	4789                	li	a5,2
80003d1c:	a839                	j	80003d3a <.L50>

80003d1e <.L49>:
#endif
    } else if (ptr->module == adc_module_adc16) {
80003d1e:	47b2                	lw	a5,12(sp)
80003d20:	0007c703          	lbu	a4,0(a5)
80003d24:	4789                	li	a5,2
80003d26:	00f71963          	bne	a4,a5,80003d38 <.L51>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        return adc16_get_status_flags(ptr->adc_base.adc16);
80003d2a:	47b2                	lw	a5,12(sp)
80003d2c:	43dc                	lw	a5,4(a5)
80003d2e:	853e                	mv	a0,a5
80003d30:	46e030ef          	jal	8000719e <adc16_get_status_flags>
80003d34:	87aa                	mv	a5,a0
80003d36:	a011                	j	80003d3a <.L50>

80003d38 <.L51>:
#else
        return status_invalid_argument;
#endif
    } else {
        return status_invalid_argument;
80003d38:	4789                	li	a5,2

80003d3a <.L50>:
    }
}
80003d3a:	853e                	mv	a0,a5
80003d3c:	40f2                	lw	ra,28(sp)
80003d3e:	6105                	addi	sp,sp,32
80003d40:	8082                	ret

Disassembly of section .text.init_trigger_mux:

80003d42 <init_trigger_mux>:
                          ((MCL_PI * 2) / BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV), &theta);
    return theta;
}

void init_trigger_mux(TRGM_Type * ptr)
{
80003d42:	7179                	addi	sp,sp,-48
80003d44:	d606                	sw	ra,44(sp)
80003d46:	c62a                	sw	a0,12(sp)
    trgm_output_t trgm_output_cfg;
    trgm_output_cfg.invert = false;
80003d48:	00010a23          	sb	zero,20(sp)
    trgm_output_cfg.type   = trgm_output_same_as_input;
80003d4c:	cc02                	sw	zero,24(sp)
    trgm_output_cfg.input  = BOARD_BLDC_PWM_TRG_ADC;
80003d4e:	04800793          	li	a5,72
80003d52:	00f10e23          	sb	a5,28(sp)
    trgm_output_config(ptr, BOARD_BLDC_TRG_ADC, &trgm_output_cfg);
80003d56:	085c                	addi	a5,sp,20
80003d58:	863e                	mv	a2,a5
80003d5a:	03400593          	li	a1,52
80003d5e:	4532                	lw	a0,12(sp)
80003d60:	33b1                	jal	80003aac <trgm_output_config>
}
80003d62:	0001                	nop
80003d64:	50b2                	lw	ra,44(sp)
80003d66:	6145                	addi	sp,sp,48
80003d68:	8082                	ret

Disassembly of section .text.init_trigger_cfg:

80003d6a <init_trigger_cfg>:

void init_trigger_cfg(uint8_t trig_ch, bool inten)
{
80003d6a:	7139                	addi	sp,sp,-64
80003d6c:	de06                	sw	ra,60(sp)
80003d6e:	87aa                	mv	a5,a0
80003d70:	872e                	mv	a4,a1
80003d72:	00f107a3          	sb	a5,15(sp)
80003d76:	87ba                	mv	a5,a4
80003d78:	00f10723          	sb	a5,14(sp)
    adc_pmt_config_t pmt_cfg;
    pmt_cfg.module = BOARD_BLDC_ADC_MODULE;
80003d7c:	4789                	li	a5,2
80003d7e:	00f10e23          	sb	a5,28(sp)
    pmt_cfg.config.adc12.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
    pmt_cfg.config.adc12.inten[0] = inten;
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
#else
    pmt_cfg.config.adc16.trig_ch   = trig_ch;
80003d82:	00f14783          	lbu	a5,15(sp)
80003d86:	02f10623          	sb	a5,44(sp)
    pmt_cfg.config.adc16.trig_len  = BOARD_BLDC_ADC_PREEMPT_TRIG_LEN;
80003d8a:	4785                	li	a5,1
80003d8c:	02f106a3          	sb	a5,45(sp)
    pmt_cfg.config.adc16.inten[0] = inten;
80003d90:	00e14783          	lbu	a5,14(sp)
80003d94:	02f10223          	sb	a5,36(sp)
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_V;
80003d98:	47a9                	li	a5,10
80003d9a:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003d9e:	f01047b7          	lui	a5,0xf0104
80003da2:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003da4:	087c                	addi	a5,sp,28
80003da6:	853e                	mv	a0,a5
80003da8:	526030ef          	jal	800072ce <hpm_adc_set_preempt_config>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC12
    pmt_cfg.config.adc12.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
    pmt_cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
#else
    pmt_cfg.config.adc16.adc_ch[0] = BOARD_BLDC_ADC_CH_U;
80003dac:	47b9                	li	a5,14
80003dae:	02f10423          	sb	a5,40(sp)
    pmt_cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003db2:	f01007b7          	lui	a5,0xf0100
80003db6:	d03e                	sw	a5,32(sp)
#endif
    hpm_adc_set_preempt_config(&pmt_cfg);
80003db8:	087c                	addi	a5,sp,28
80003dba:	853e                	mv	a0,a5
80003dbc:	512030ef          	jal	800072ce <hpm_adc_set_preempt_config>
}
80003dc0:	0001                	nop
80003dc2:	50f2                	lw	ra,60(sp)
80003dc4:	6121                	addi	sp,sp,64
80003dc6:	8082                	ret

Disassembly of section .text.adc_init:

80003dc8 <adc_init>:

void adc_init(void)
{
80003dc8:	7139                	addi	sp,sp,-64
80003dca:	de06                	sw	ra,60(sp)
    adc_config_t cfg;
    adc_channel_config_t ch_cfg;
    cfg.module = BOARD_BLDC_ADC_MODULE;
80003dcc:	4789                	li	a5,2
80003dce:	00f10e23          	sb	a5,28(sp)
    hpm_adc_init_default_config(&cfg);
80003dd2:	087c                	addi	a5,sp,28
80003dd4:	853e                	mv	a0,a5
80003dd6:	418030ef          	jal	800071ee <hpm_adc_init_default_config>
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_U_BASE;
    hpm_adc_init(&cfg);
    cfg.adc_base.adc12 = BOARD_BLDC_ADC_V_BASE;
    hpm_adc_init(&cfg);
#else
    board_init_adc_clock(BOARD_BLDC_ADC_U_BASE, true);
80003dda:	4585                	li	a1,1
80003ddc:	f0100537          	lui	a0,0xf0100
80003de0:	7e3000ef          	jal	80004dc2 <board_init_adc_clock>
    board_init_adc_clock(BOARD_BLDC_ADC_V_BASE, true);
80003de4:	4585                	li	a1,1
80003de6:	f0104537          	lui	a0,0xf0104
80003dea:	7d9000ef          	jal	80004dc2 <board_init_adc_clock>
    cfg.config.adc16.res            = adc16_res_16_bits;
80003dee:	47d5                	li	a5,21
80003df0:	02f10223          	sb	a5,36(sp)
    cfg.config.adc16.conv_mode      = adc16_conv_mode_preemption;
80003df4:	478d                	li	a5,3
80003df6:	02f102a3          	sb	a5,37(sp)
    cfg.config.adc16.adc_clk_div    = adc16_clock_divider_4;
80003dfa:	4791                	li	a5,4
80003dfc:	d43e                	sw	a5,40(sp)
    cfg.config.adc16.sel_sync_ahb   = false;
80003dfe:	02010723          	sb	zero,46(sp)
    cfg.config.adc16.adc_ahb_en = true;
80003e02:	4785                	li	a5,1
80003e04:	02f107a3          	sb	a5,47(sp)

    cfg.adc_base.adc16 = BOARD_BLDC_ADC_U_BASE;
80003e08:	f01007b7          	lui	a5,0xf0100
80003e0c:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003e0e:	087c                	addi	a5,sp,28
80003e10:	853e                	mv	a0,a5
80003e12:	43c030ef          	jal	8000724e <hpm_adc_init>
    cfg.adc_base.adc16 = BOARD_BLDC_ADC_V_BASE;
80003e16:	f01047b7          	lui	a5,0xf0104
80003e1a:	d03e                	sw	a5,32(sp)
    hpm_adc_init(&cfg);
80003e1c:	087c                	addi	a5,sp,28
80003e1e:	853e                	mv	a0,a5
80003e20:	42e030ef          	jal	8000724e <hpm_adc_init>
#endif

    ch_cfg.module = BOARD_BLDC_ADC_MODULE;
80003e24:	4789                	li	a5,2
80003e26:	00f10423          	sb	a5,8(sp)
    hpm_adc_init_channel_default_config(&ch_cfg);
80003e2a:	003c                	addi	a5,sp,8
80003e2c:	853e                	mv	a0,a5
80003e2e:	3f0030ef          	jal	8000721e <hpm_adc_init_channel_default_config>
    hpm_adc_channel_init(&ch_cfg);
    ch_cfg.adc_base.adc12                = BOARD_BLDC_ADC_V_BASE;
    ch_cfg.config.adc12_ch.ch            = BOARD_BLDC_ADC_CH_V;
    hpm_adc_channel_init(&ch_cfg);
#else
    ch_cfg.config.adc16_ch.sample_cycle  = 20;
80003e32:	47d1                	li	a5,20
80003e34:	cc3e                	sw	a5,24(sp)
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_U_BASE;
80003e36:	f01007b7          	lui	a5,0xf0100
80003e3a:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_U;
80003e3c:	47b9                	li	a5,14
80003e3e:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003e42:	003c                	addi	a5,sp,8
80003e44:	853e                	mv	a0,a5
80003e46:	448030ef          	jal	8000728e <hpm_adc_channel_init>
    ch_cfg.adc_base.adc16                = BOARD_BLDC_ADC_V_BASE;
80003e4a:	f01047b7          	lui	a5,0xf0104
80003e4e:	c63e                	sw	a5,12(sp)
    ch_cfg.config.adc16_ch.ch            = BOARD_BLDC_ADC_CH_V;
80003e50:	47a9                	li	a5,10
80003e52:	00f10823          	sb	a5,16(sp)
    hpm_adc_channel_init(&ch_cfg);
80003e56:	003c                	addi	a5,sp,8
80003e58:	853e                	mv	a0,a5
80003e5a:	434030ef          	jal	8000728e <hpm_adc_channel_init>
#endif

    init_trigger_mux(BOARD_BLDCPWM_TRGM);
80003e5e:	f047c537          	lui	a0,0xf047c
80003e62:	35c5                	jal	80003d42 <init_trigger_mux>
    init_trigger_cfg(BOARD_BLDC_ADC_TRG, true); // 依靠 DMA
80003e64:	4585                	li	a1,1
80003e66:	4501                	li	a0,0
80003e68:	3709                	jal	80003d6a <init_trigger_cfg>

#if BOARD_BLDC_ADC_MODULE == ADCX_MODULE_ADC16
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_U_BASE, BOARD_BLDC_ADC_TRG);
80003e6a:	4581                	li	a1,0
80003e6c:	f0100537          	lui	a0,0xf0100
80003e70:	562050ef          	jal	800093d2 <adc16_enable_pmt_queue>
    adc16_enable_pmt_queue(BOARD_BLDC_ADC_V_BASE, BOARD_BLDC_ADC_TRG);
80003e74:	4581                	li	a1,0
80003e76:	f0104537          	lui	a0,0xf0104
80003e7a:	558050ef          	jal	800093d2 <adc16_enable_pmt_queue>
#endif

    hpm_adc_init_pmt_dma(&hpm_adc_u, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCU_INDEX]));
80003e7e:	002007b7          	lui	a5,0x200
80003e82:	00078793          	mv	a5,a5
80003e86:	85be                	mv	a1,a5
80003e88:	4501                	li	a0,0
80003e8a:	e80ff0ef          	jal	8000350a <core_local_mem_to_sys_address>
80003e8e:	87aa                	mv	a5,a0
80003e90:	85be                	mv	a1,a5
80003e92:	8b818513          	addi	a0,gp,-1864 # 12000b8 <hpm_adc_u>
80003e96:	478030ef          	jal	8000730e <hpm_adc_init_pmt_dma>
    hpm_adc_init_pmt_dma(&hpm_adc_v, core_local_mem_to_sys_address(BOARD_RUNNING_CORE, (uint32_t)adc_buff[ADCV_INDEX]));
80003e9a:	002007b7          	lui	a5,0x200
80003e9e:	0c078793          	addi	a5,a5,192 # 2000c0 <adc_buff+0xc0>
80003ea2:	85be                	mv	a1,a5
80003ea4:	4501                	li	a0,0
80003ea6:	e64ff0ef          	jal	8000350a <core_local_mem_to_sys_address>
80003eaa:	87aa                	mv	a5,a0
80003eac:	85be                	mv	a1,a5
80003eae:	8b018513          	addi	a0,gp,-1872 # 12000b0 <hpm_adc_v>
80003eb2:	45c030ef          	jal	8000730e <hpm_adc_init_pmt_dma>

    hpm_adc_enable_interrupts(&hpm_adc_u, BOARD_BLDC_ADC_TRIG_FLAG);
80003eb6:	800005b7          	lui	a1,0x80000
80003eba:	8b818513          	addi	a0,gp,-1864 # 12000b8 <hpm_adc_u>
80003ebe:	4b6030ef          	jal	80007374 <hpm_adc_enable_interrupts>
}
80003ec2:	0001                	nop
80003ec4:	50f2                	lw	ra,60(sp)
80003ec6:	6121                	addi	sp,sp,64
80003ec8:	8082                	ret

Disassembly of section .text.motor_adc_midpoint:

80003eca <motor_adc_midpoint>:

void motor_adc_midpoint(void)
{
80003eca:	1101                	addi	sp,sp,-32
80003ecc:	ce06                	sw	ra,28(sp)
    uint32_t adc_u_sum = 0;
80003ece:	c602                	sw	zero,12(sp)
    uint32_t adc_v_sum = 0;
80003ed0:	c402                	sw	zero,8(sp)
    uint32_t times = 0;
80003ed2:	c202                	sw	zero,4(sp)

80003ed4 <.L70>:
#endif

/* get cache control register value */
ATTR_ALWAYS_INLINE static inline uint32_t l1c_get_control(void)
{
    return read_csr(CSR_MCACHE_CTL);
80003ed4:	7ca027f3          	csrr	a5,0x7ca
80003ed8:	c03e                	sw	a5,0(sp)
80003eda:	4782                	lw	a5,0(sp)

80003edc <.LBE33>:
80003edc:	0001                	nop

80003ede <.LBE31>:
}

ATTR_ALWAYS_INLINE static inline bool l1c_dc_is_enabled(void)
{
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
80003ede:	8b89                	andi	a5,a5,2
80003ee0:	00f037b3          	snez	a5,a5
80003ee4:	0ff7f793          	zext.b	a5,a5

80003ee8 <.LBE29>:
    do {
        if (l1c_dc_is_enabled()) {
80003ee8:	cb91                	beqz	a5,80003efc <.L67>
            l1c_dc_invalidate((uint32_t)adc_buff, sizeof(adc_buff));
80003eea:	002007b7          	lui	a5,0x200
80003eee:	00078793          	mv	a5,a5
80003ef2:	24000593          	li	a1,576
80003ef6:	853e                	mv	a0,a5
80003ef8:	353000ef          	jal	80004a4a <l1c_dc_invalidate>

80003efc <.L67>:
        }
        
        adc_u_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[0][BOARD_BLDC_ADC_TRG*4]);
80003efc:	002007b7          	lui	a5,0x200
80003f00:	00078793          	mv	a5,a5
80003f04:	439c                	lw	a5,0(a5)
80003f06:	0047d713          	srli	a4,a5,0x4
80003f0a:	6785                	lui	a5,0x1
80003f0c:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003f0e:	8ff9                	and	a5,a5,a4
80003f10:	4732                	lw	a4,12(sp)
80003f12:	97ba                	add	a5,a5,a4
80003f14:	c63e                	sw	a5,12(sp)
        adc_v_sum += MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[1][BOARD_BLDC_ADC_TRG*4]);
80003f16:	002007b7          	lui	a5,0x200
80003f1a:	00078793          	mv	a5,a5
80003f1e:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80003f22:	0047d713          	srli	a4,a5,0x4
80003f26:	6785                	lui	a5,0x1
80003f28:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003f2a:	8ff9                	and	a5,a5,a4
80003f2c:	4722                	lw	a4,8(sp)
80003f2e:	97ba                	add	a5,a5,a4
80003f30:	c43e                	sw	a5,8(sp)
        times++;
80003f32:	4792                	lw	a5,4(sp)
80003f34:	0785                	addi	a5,a5,1
80003f36:	c23e                	sw	a5,4(sp)
        board_delay_ms(1);
80003f38:	4505                	li	a0,1
80003f3a:	08c040ef          	jal	80007fc6 <board_delay_ms>
        if (times >= CURRENT_SET_TIME_MS) {
80003f3e:	4712                	lw	a4,4(sp)
80003f40:	0c700793          	li	a5,199
80003f44:	00e7e363          	bltu	a5,a4,80003f4a <.L72>
        if (l1c_dc_is_enabled()) {
80003f48:	b771                	j	80003ed4 <.L70>

80003f4a <.L72>:
            break;
80003f4a:	0001                	nop
        }
    } while (1);
    
    adc_u_midpoint = adc_u_sum / CURRENT_SET_TIME_MS;
80003f4c:	4732                	lw	a4,12(sp)
80003f4e:	51eb87b7          	lui	a5,0x51eb8
80003f52:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003f56:	02f737b3          	mulhu	a5,a4,a5
80003f5a:	0067d713          	srli	a4,a5,0x6
80003f5e:	002007b7          	lui	a5,0x200
80003f62:	24e7a023          	sw	a4,576(a5) # 200240 <adc_u_midpoint>
    adc_v_midpoint = adc_v_sum / CURRENT_SET_TIME_MS;
80003f66:	4722                	lw	a4,8(sp)
80003f68:	51eb87b7          	lui	a5,0x51eb8
80003f6c:	51f78793          	addi	a5,a5,1311 # 51eb851f <_extram_size+0x4feb851f>
80003f70:	02f737b3          	mulhu	a5,a4,a5
80003f74:	0067d713          	srli	a4,a5,0x6
80003f78:	002007b7          	lui	a5,0x200
80003f7c:	24e7a223          	sw	a4,580(a5) # 200244 <adc_v_midpoint>
}
80003f80:	0001                	nop
80003f82:	40f2                	lw	ra,28(sp)
80003f84:	6105                	addi	sp,sp,32
80003f86:	8082                	ret

Disassembly of section .text.get_current_v:

80003f88 <get_current_v>:

int32_t get_current_u(void) {
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCU_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_u_midpoint;
}
int32_t get_current_v(void) {
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCV_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_v_midpoint;
80003f88:	002007b7          	lui	a5,0x200
80003f8c:	00078793          	mv	a5,a5
80003f90:	0c07a783          	lw	a5,192(a5) # 2000c0 <adc_buff+0xc0>
80003f94:	0047d713          	srli	a4,a5,0x4
80003f98:	6785                	lui	a5,0x1
80003f9a:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80003f9c:	8f7d                	and	a4,a4,a5
80003f9e:	002007b7          	lui	a5,0x200
80003fa2:	2447a783          	lw	a5,580(a5) # 200244 <adc_v_midpoint>
80003fa6:	40f707b3          	sub	a5,a4,a5
}
80003faa:	853e                	mv	a0,a5
80003fac:	8082                	ret

Disassembly of section .text.bdc_pwm_init:

80003fae <bdc_pwm_init>:

void bdc_pwm_init(uint32_t freq_hz)
{
80003fae:	7175                	addi	sp,sp,-144
80003fb0:	c706                	sw	ra,140(sp)
80003fb2:	c62a                	sw	a0,12(sp)
    uint32_t bus_freq = clock_get_frequency(MOTOR_PWM_CLOCK_NAME);
80003fb4:	015207b7          	lui	a5,0x1520
80003fb8:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80003fbc:	173030ef          	jal	8000792e <clock_get_frequency>
80003fc0:	deaa                	sw	a0,124(sp)
    motor_reload = bus_freq / freq_hz - 1;
80003fc2:	5776                	lw	a4,124(sp)
80003fc4:	47b2                	lw	a5,12(sp)
80003fc6:	02f757b3          	divu	a5,a4,a5
80003fca:	fff78713          	addi	a4,a5,-1
80003fce:	88e1a023          	sw	a4,-1920(gp) # 1200080 <motor_reload>

    pwmv2_deinit(MOTOR_PWM);
80003fd2:	f0424537          	lui	a0,0xf0424
80003fd6:	12d040ef          	jal	80008902 <pwmv2_deinit>

    pwmv2_cmp_config_t cmp_cfg[2] = {0};
80003fda:	ca82                	sw	zero,84(sp)
80003fdc:	cc82                	sw	zero,88(sp)
80003fde:	ce82                	sw	zero,92(sp)
80003fe0:	d082                	sw	zero,96(sp)
80003fe2:	d282                	sw	zero,100(sp)
80003fe4:	d482                	sw	zero,104(sp)
80003fe6:	d682                	sw	zero,108(sp)
80003fe8:	d882                	sw	zero,112(sp)
    pwmv2_pair_config_t pwm_cfg = {0};
80003fea:	ce02                	sw	zero,28(sp)
80003fec:	d002                	sw	zero,32(sp)
80003fee:	d202                	sw	zero,36(sp)
80003ff0:	d402                	sw	zero,40(sp)
80003ff2:	d602                	sw	zero,44(sp)
80003ff4:	d802                	sw	zero,48(sp)
80003ff6:	da02                	sw	zero,52(sp)
80003ff8:	dc02                	sw	zero,56(sp)
80003ffa:	de02                	sw	zero,60(sp)
80003ffc:	c082                	sw	zero,64(sp)
80003ffe:	c282                	sw	zero,68(sp)
80004000:	c482                	sw	zero,72(sp)
80004002:	c682                	sw	zero,76(sp)
80004004:	c882                	sw	zero,80(sp)

    cmp_cfg[0].cmp = motor_reload; 
80004006:	8801a783          	lw	a5,-1920(gp) # 1200080 <motor_reload>
8000400a:	cabe                	sw	a5,84(sp)
    cmp_cfg[0].enable_half_cmp = false;
8000400c:	04010c23          	sb	zero,88(sp)
    cmp_cfg[0].enable_hrcmp = false;
80004010:	04010ca3          	sb	zero,89(sp)
    cmp_cfg[0].cmp_source = cmp_value_from_shadow_val;
80004014:	04010d23          	sb	zero,90(sp)
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(1);
80004018:	4785                	li	a5,1
8000401a:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[0].update_trigger = pwm_shadow_register_update_on_reload;
8000401e:	4789                	li	a5,2
80004020:	04f10f23          	sb	a5,94(sp)
    
    cmp_cfg[1].cmp = motor_reload;
80004024:	8801a783          	lw	a5,-1920(gp) # 1200080 <motor_reload>
80004028:	d2be                	sw	a5,100(sp)
    cmp_cfg[1].enable_half_cmp = false;
8000402a:	06010423          	sb	zero,104(sp)
    cmp_cfg[1].enable_hrcmp = false;
8000402e:	060104a3          	sb	zero,105(sp)
    cmp_cfg[1].cmp_source = cmp_value_from_shadow_val;
80004032:	06010523          	sb	zero,106(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(2);
80004036:	4789                	li	a5,2
80004038:	06f10623          	sb	a5,108(sp)
    cmp_cfg[1].update_trigger = pwm_shadow_register_update_on_reload;
8000403c:	4789                	li	a5,2
8000403e:	06f10723          	sb	a5,110(sp)

    pwmv2_get_default_config(&pwm_cfg.pwm[0]);
80004042:	087c                	addi	a5,sp,28
80004044:	853e                	mv	a0,a5
80004046:	7d9020ef          	jal	8000701e <pwmv2_get_default_config>
    pwmv2_get_default_config(&pwm_cfg.pwm[1]);
8000404a:	087c                	addi	a5,sp,28
8000404c:	07f1                	addi	a5,a5,28
8000404e:	853e                	mv	a0,a5
80004050:	7cf020ef          	jal	8000701e <pwmv2_get_default_config>
    
    pwm_cfg.pwm[0].enable_output = true;
80004054:	4785                	li	a5,1
80004056:	00f10e23          	sb	a5,28(sp)
    pwm_cfg.pwm[0].update_trigger = pwm_reload_update_on_reload;
8000405a:	4789                	li	a5,2
8000405c:	02f10323          	sb	a5,38(sp)
    pwm_cfg.pwm[0].dead_zone_in_half_cycle = 100; 
80004060:	06400793          	li	a5,100
80004064:	d83e                	sw	a5,48(sp)
    
    pwm_cfg.pwm[1].enable_output = true;
80004066:	4785                	li	a5,1
80004068:	02f10c23          	sb	a5,56(sp)
    pwm_cfg.pwm[1].update_trigger = pwm_reload_update_on_reload;
8000406c:	4789                	li	a5,2
8000406e:	04f10123          	sb	a5,66(sp)
    pwm_cfg.pwm[1].dead_zone_in_half_cycle = 100; 
80004072:	06400793          	li	a5,100
80004076:	c6be                	sw	a5,76(sp)

    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_0);
80004078:	4581                	li	a1,0
8000407a:	f0424537          	lui	a0,0xf0424
8000407e:	3e49                	jal	80003c10 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_0);
80004080:	4581                	li	a1,0
80004082:	f0424537          	lui	a0,0xf0424
80004086:	0e4030ef          	jal	8000716a <pwmv2_reset_counter>
    pwmv2_disable_counter(MOTOR_PWM, pwm_counter_1); 
8000408a:	4585                	li	a1,1
8000408c:	f0424537          	lui	a0,0xf0424
80004090:	3641                	jal	80003c10 <pwmv2_disable_counter>
    pwmv2_reset_counter(MOTOR_PWM, pwm_counter_1);  
80004092:	4585                	li	a1,1
80004094:	f0424537          	lui	a0,0xf0424
80004098:	0d2030ef          	jal	8000716a <pwmv2_reset_counter>

    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_0, &pwm_cfg, PWMV2_CMP_INDEX(0), &cmp_cfg[0], 2);
8000409c:	08d8                	addi	a4,sp,84
8000409e:	0870                	addi	a2,sp,28
800040a0:	4789                	li	a5,2
800040a2:	4681                	li	a3,0
800040a4:	4581                	li	a1,0
800040a6:	f0424537          	lui	a0,0xf0424
800040aa:	297040ef          	jal	80008b40 <pwmv2_setup_waveform_in_pair>
    
    cmp_cfg[0].cmp_source_index = PWMV2_SHADOW_INDEX(3);
800040ae:	478d                	li	a5,3
800040b0:	04f10e23          	sb	a5,92(sp)
    cmp_cfg[1].cmp_source_index = PWMV2_SHADOW_INDEX(4);
800040b4:	4791                	li	a5,4
800040b6:	06f10623          	sb	a5,108(sp)
    pwmv2_setup_waveform_in_pair(MOTOR_PWM, pwm_channel_2, &pwm_cfg, PWMV2_CMP_INDEX(4), &cmp_cfg[0], 2);
800040ba:	08d8                	addi	a4,sp,84
800040bc:	0870                	addi	a2,sp,28
800040be:	4789                	li	a5,2
800040c0:	4691                	li	a3,4
800040c2:	4589                	li	a1,2
800040c4:	f0424537          	lui	a0,0xf0424
800040c8:	279040ef          	jal	80008b40 <pwmv2_setup_waveform_in_pair>

    pwmv2_select_cmp_source(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, cmp_value_from_shadow_val, PWMV2_SHADOW_INDEX(9));
800040cc:	46a5                	li	a3,9
800040ce:	4601                	li	a2,0
800040d0:	45c1                	li	a1,16
800040d2:	f0424537          	lui	a0,0xf0424
800040d6:	36a5                	jal	80003c3e <pwmv2_select_cmp_source>
    pwmv2_set_trigout_cmp_index(MOTOR_PWM, BOARD_BLDC_PWM_TRIG_OUT_CHN, BOARD_BLDCPWM_CMP_TRIG_CMP);
800040d8:	4641                	li	a2,16
800040da:	4581                	li	a1,0
800040dc:	f0424537          	lui	a0,0xf0424
800040e0:	3c25                	jal	80003b18 <pwmv2_set_trigout_cmp_index>
    pwmv2_cmp_select_counter(MOTOR_PWM, BOARD_BLDCPWM_CMP_TRIG_CMP, pwm_counter_0);
800040e2:	4601                	li	a2,0
800040e4:	45c1                	li	a1,16
800040e6:	f0424537          	lui	a0,0xf0424
800040ea:	3e4d                	jal	80003c9c <pwmv2_cmp_select_counter>

    pwmv2_shadow_register_unlock(MOTOR_PWM);
800040ec:	f0424537          	lui	a0,0xf0424
800040f0:	3c09                	jal	80003b02 <pwmv2_shadow_register_unlock>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(0), motor_reload, 0, false);
800040f2:	8801a783          	lw	a5,-1920(gp) # 1200080 <motor_reload>
800040f6:	4701                	li	a4,0
800040f8:	4681                	li	a3,0
800040fa:	863e                	mv	a2,a5
800040fc:	4581                	li	a1,0
800040fe:	f0424537          	lui	a0,0xf0424
80004102:	7e1020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    
    uint32_t turn_on_zero  = motor_reload + 1; 
80004106:	8801a783          	lw	a5,-1920(gp) # 1200080 <motor_reload>
8000410a:	0785                	addi	a5,a5,1
8000410c:	dcbe                	sw	a5,120(sp)
    uint32_t turn_off_zero = 0;
8000410e:	da82                	sw	zero,116(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on_zero, 0, false); 
80004110:	4701                	li	a4,0
80004112:	4681                	li	a3,0
80004114:	5666                	lw	a2,120(sp)
80004116:	4585                	li	a1,1
80004118:	f0424537          	lui	a0,0xf0424
8000411c:	7c7020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off_zero, 0, false); 
80004120:	4701                	li	a4,0
80004122:	4681                	li	a3,0
80004124:	5656                	lw	a2,116(sp)
80004126:	4589                	li	a1,2
80004128:	f0424537          	lui	a0,0xf0424
8000412c:	7b7020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on_zero, 0, false); 
80004130:	4701                	li	a4,0
80004132:	4681                	li	a3,0
80004134:	5666                	lw	a2,120(sp)
80004136:	458d                	li	a1,3
80004138:	f0424537          	lui	a0,0xf0424
8000413c:	7a7020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off_zero, 0, false); 
80004140:	4701                	li	a4,0
80004142:	4681                	li	a3,0
80004144:	5656                	lw	a2,116(sp)
80004146:	4591                	li	a1,4
80004148:	f0424537          	lui	a0,0xf0424
8000414c:	797020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(9), 1, 0, false);
80004150:	4701                	li	a4,0
80004152:	4681                	li	a3,0
80004154:	4605                	li	a2,1
80004156:	45a5                	li	a1,9
80004158:	f0424537          	lui	a0,0xf0424
8000415c:	787020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    pwmv2_shadow_register_lock(MOTOR_PWM);
80004160:	f0424537          	lui	a0,0xf0424
80004164:	6fb020ef          	jal	8000705e <pwmv2_shadow_register_lock>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_0, PWMV2_SHADOW_INDEX(0));
80004168:	4601                	li	a2,0
8000416a:	4581                	li	a1,0
8000416c:	f0424537          	lui	a0,0xf0424
80004170:	3415                	jal	80003b94 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_0);
80004172:	4581                	li	a1,0
80004174:	f0424537          	lui	a0,0xf0424
80004178:	348d                	jal	80003bda <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_0, pwm_reload_update_on_reload);
8000417a:	4609                	li	a2,2
8000417c:	4581                	li	a1,0
8000417e:	f0424537          	lui	a0,0xf0424
80004182:	7a1020ef          	jal	80007122 <pwmv2_set_reload_update_time>

    pwmv2_counter_select_data_offset_from_shadow_value(MOTOR_PWM, pwm_counter_1, PWMV2_SHADOW_INDEX(0));
80004186:	4601                	li	a2,0
80004188:	4585                	li	a1,1
8000418a:	f0424537          	lui	a0,0xf0424
8000418e:	3419                	jal	80003b94 <pwmv2_counter_select_data_offset_from_shadow_value>
    pwmv2_counter_burst_disable(MOTOR_PWM, pwm_counter_1);
80004190:	4585                	li	a1,1
80004192:	f0424537          	lui	a0,0xf0424
80004196:	3491                	jal	80003bda <pwmv2_counter_burst_disable>
    pwmv2_set_reload_update_time(MOTOR_PWM, pwm_counter_1, pwm_reload_update_on_reload);
80004198:	4609                	li	a2,2
8000419a:	4585                	li	a1,1
8000419c:	f0424537          	lui	a0,0xf0424
800041a0:	783020ef          	jal	80007122 <pwmv2_set_reload_update_time>

    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
800041a4:	f0424537          	lui	a0,0xf0424
800041a8:	69f020ef          	jal	80007046 <pwmv2_issue_shadow_register_lock_event>
    
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
800041ac:	4581                	li	a1,0
800041ae:	f0424537          	lui	a0,0xf0424
800041b2:	3275                	jal	80003b5e <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
800041b4:	4585                	li	a1,1
800041b6:	f0424537          	lui	a0,0xf0424
800041ba:	3255                	jal	80003b5e <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
800041bc:	4589                	li	a1,2
800041be:	f0424537          	lui	a0,0xf0424
800041c2:	3a71                	jal	80003b5e <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
800041c4:	458d                	li	a1,3
800041c6:	f0424537          	lui	a0,0xf0424
800041ca:	3a51                	jal	80003b5e <pwmv2_disable_software_force>

    pwmv2_enable_multi_counter_sync(MOTOR_PWM, 0x03);
800041cc:	458d                	li	a1,3
800041ce:	f0424537          	lui	a0,0xf0424
800041d2:	6a5020ef          	jal	80007076 <pwmv2_enable_multi_counter_sync>
    pwmv2_start_pwm_output_sync(MOTOR_PWM, 0x03);
800041d6:	458d                	li	a1,3
800041d8:	f0424537          	lui	a0,0xf0424
800041dc:	6db020ef          	jal	800070b6 <pwmv2_start_pwm_output_sync>
}
800041e0:	0001                	nop
800041e2:	40ba                	lw	ra,140(sp)
800041e4:	6149                	addi	sp,sp,144
800041e6:	8082                	ret

Disassembly of section .text.bdc_set_duty:

800041e8 <bdc_set_duty>:

void bdc_set_duty(float duty_percent)
{
800041e8:	7139                	addi	sp,sp,-64
800041ea:	de06                	sw	ra,60(sp)
800041ec:	e62a                	fsw	fa0,12(sp)
    uint32_t duty_u, duty_v, turn_on, turn_off;

    if (duty_percent > 90.0f) duty_percent = 90.0f;
800041ee:	6732                	flw	fa4,12(sp)
800041f0:	800037b7          	lui	a5,0x80003
800041f4:	15c7a787          	flw	fa5,348(a5) # 8000315c <.LC1>
800041f8:	a0e797d3          	flt.s	a5,fa5,fa4
800041fc:	e391                	bnez	a5,80004200 <.L83>
800041fe:	a031                	j	8000420a <.L79>

80004200 <.L83>:
80004200:	800037b7          	lui	a5,0x80003
80004204:	15c7a787          	flw	fa5,348(a5) # 8000315c <.LC1>
80004208:	e63e                	fsw	fa5,12(sp)

8000420a <.L79>:
    if (duty_percent < -90.0f) duty_percent = -90.0f;
8000420a:	6732                	flw	fa4,12(sp)
8000420c:	800037b7          	lui	a5,0x80003
80004210:	1607a787          	flw	fa5,352(a5) # 80003160 <.LC2>
80004214:	a0f717d3          	flt.s	a5,fa4,fa5
80004218:	e391                	bnez	a5,8000421c <.L84>
8000421a:	a031                	j	80004226 <.L81>

8000421c <.L84>:
8000421c:	800037b7          	lui	a5,0x80003
80004220:	1607a787          	flw	fa5,352(a5) # 80003160 <.LC2>
80004224:	e63e                	fsw	fa5,12(sp)

80004226 <.L81>:

    float u_percent = 50.0f + (duty_percent / 2.0f);
80004226:	6732                	flw	fa4,12(sp)
80004228:	800037b7          	lui	a5,0x80003
8000422c:	1647a787          	flw	fa5,356(a5) # 80003164 <.LC3>
80004230:	18f77753          	fdiv.s	fa4,fa4,fa5
80004234:	800037b7          	lui	a5,0x80003
80004238:	1687a787          	flw	fa5,360(a5) # 80003168 <.LC4>
8000423c:	00f777d3          	fadd.s	fa5,fa4,fa5
80004240:	f63e                	fsw	fa5,44(sp)
    float v_percent = 50.0f - (duty_percent / 2.0f);
80004242:	6732                	flw	fa4,12(sp)
80004244:	800037b7          	lui	a5,0x80003
80004248:	1647a787          	flw	fa5,356(a5) # 80003164 <.LC3>
8000424c:	18f777d3          	fdiv.s	fa5,fa4,fa5
80004250:	800037b7          	lui	a5,0x80003
80004254:	1687a707          	flw	fa4,360(a5) # 80003168 <.LC4>
80004258:	08f777d3          	fsub.s	fa5,fa4,fa5
8000425c:	f43e                	fsw	fa5,40(sp)

    pwmv2_shadow_register_unlock(MOTOR_PWM);
8000425e:	f0424537          	lui	a0,0xf0424
80004262:	3045                	jal	80003b02 <pwmv2_shadow_register_unlock>

    duty_u = (uint32_t)((motor_reload * u_percent) / 100.0f);
80004264:	8801a783          	lw	a5,-1920(gp) # 1200080 <motor_reload>
80004268:	d017f753          	fcvt.s.wu	fa4,a5
8000426c:	77b2                	flw	fa5,44(sp)
8000426e:	10f77753          	fmul.s	fa4,fa4,fa5
80004272:	800037b7          	lui	a5,0x80003
80004276:	16c7a787          	flw	fa5,364(a5) # 8000316c <.LC5>
8000427a:	18f777d3          	fdiv.s	fa5,fa4,fa5
8000427e:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
80004282:	d23e                	sw	a5,36(sp)
    turn_on  = (motor_reload - duty_u) / 2;
80004284:	8801a703          	lw	a4,-1920(gp) # 1200080 <motor_reload>
80004288:	5792                	lw	a5,36(sp)
8000428a:	40f707b3          	sub	a5,a4,a5
8000428e:	8385                	srli	a5,a5,0x1
80004290:	d03e                	sw	a5,32(sp)
    turn_off = (motor_reload + duty_u) / 2;
80004292:	8801a703          	lw	a4,-1920(gp) # 1200080 <motor_reload>
80004296:	5792                	lw	a5,36(sp)
80004298:	97ba                	add	a5,a5,a4
8000429a:	8385                	srli	a5,a5,0x1
8000429c:	ce3e                	sw	a5,28(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(1), turn_on, 0, false);
8000429e:	4701                	li	a4,0
800042a0:	4681                	li	a3,0
800042a2:	5602                	lw	a2,32(sp)
800042a4:	4585                	li	a1,1
800042a6:	f0424537          	lui	a0,0xf0424
800042aa:	639020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(2), turn_off, 0, false);
800042ae:	4701                	li	a4,0
800042b0:	4681                	li	a3,0
800042b2:	4672                	lw	a2,28(sp)
800042b4:	4589                	li	a1,2
800042b6:	f0424537          	lui	a0,0xf0424
800042ba:	629020ef          	jal	800070e2 <pwmv2_set_shadow_val>

    duty_v = (uint32_t)((motor_reload * v_percent) / 100.0f);
800042be:	8801a783          	lw	a5,-1920(gp) # 1200080 <motor_reload>
800042c2:	d017f753          	fcvt.s.wu	fa4,a5
800042c6:	77a2                	flw	fa5,40(sp)
800042c8:	10f77753          	fmul.s	fa4,fa4,fa5
800042cc:	800037b7          	lui	a5,0x80003
800042d0:	16c7a787          	flw	fa5,364(a5) # 8000316c <.LC5>
800042d4:	18f777d3          	fdiv.s	fa5,fa4,fa5
800042d8:	c01797d3          	fcvt.wu.s	a5,fa5,rtz
800042dc:	cc3e                	sw	a5,24(sp)
    turn_on  = (motor_reload - duty_v) / 2;
800042de:	8801a703          	lw	a4,-1920(gp) # 1200080 <motor_reload>
800042e2:	47e2                	lw	a5,24(sp)
800042e4:	40f707b3          	sub	a5,a4,a5
800042e8:	8385                	srli	a5,a5,0x1
800042ea:	d03e                	sw	a5,32(sp)
    turn_off = (motor_reload + duty_v) / 2;
800042ec:	8801a703          	lw	a4,-1920(gp) # 1200080 <motor_reload>
800042f0:	47e2                	lw	a5,24(sp)
800042f2:	97ba                	add	a5,a5,a4
800042f4:	8385                	srli	a5,a5,0x1
800042f6:	ce3e                	sw	a5,28(sp)
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(3), turn_on, 0, false);
800042f8:	4701                	li	a4,0
800042fa:	4681                	li	a3,0
800042fc:	5602                	lw	a2,32(sp)
800042fe:	458d                	li	a1,3
80004300:	f0424537          	lui	a0,0xf0424
80004304:	5df020ef          	jal	800070e2 <pwmv2_set_shadow_val>
    pwmv2_set_shadow_val(MOTOR_PWM, PWMV2_SHADOW_INDEX(4), turn_off, 0, false);
80004308:	4701                	li	a4,0
8000430a:	4681                	li	a3,0
8000430c:	4672                	lw	a2,28(sp)
8000430e:	4591                	li	a1,4
80004310:	f0424537          	lui	a0,0xf0424
80004314:	5cf020ef          	jal	800070e2 <pwmv2_set_shadow_val>

    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_H);
80004318:	4581                	li	a1,0
8000431a:	f0424537          	lui	a0,0xf0424
8000431e:	3081                	jal	80003b5e <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_U_L);
80004320:	4585                	li	a1,1
80004322:	f0424537          	lui	a0,0xf0424
80004326:	3825                	jal	80003b5e <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_H);
80004328:	4589                	li	a1,2
8000432a:	f0424537          	lui	a0,0xf0424
8000432e:	3805                	jal	80003b5e <pwmv2_disable_software_force>
    pwmv2_disable_software_force(MOTOR_PWM, PWM_V_L);
80004330:	458d                	li	a1,3
80004332:	f0424537          	lui	a0,0xf0424
80004336:	3025                	jal	80003b5e <pwmv2_disable_software_force>

    pwmv2_shadow_register_lock(MOTOR_PWM);
80004338:	f0424537          	lui	a0,0xf0424
8000433c:	523020ef          	jal	8000705e <pwmv2_shadow_register_lock>
    pwmv2_issue_shadow_register_lock_event(MOTOR_PWM);
80004340:	f0424537          	lui	a0,0xf0424
80004344:	503020ef          	jal	80007046 <pwmv2_issue_shadow_register_lock_event>
}
80004348:	0001                	nop
8000434a:	50f2                	lw	ra,60(sp)
8000434c:	6121                	addi	sp,sp,64
8000434e:	8082                	ret

Disassembly of section .text.calculate_mt_speed:

80004350 <calculate_mt_speed>:
MT_Speed_Calc_t mt_calc = {0.0f, 0.0f, 0.0f, 0.0f};

volatile float motor_position_rad = 0.0f;

float calculate_mt_speed(MT_Speed_Calc_t *mt, float current_theta, float dt)
{
80004350:	1101                	addi	sp,sp,-32
80004352:	c62a                	sw	a0,12(sp)
80004354:	e42a                	fsw	fa0,8(sp)
80004356:	e22e                	fsw	fa1,4(sp)
    float current_speed;
    float theta_delta = current_theta - mt->theta_last;
80004358:	47b2                	lw	a5,12(sp)
8000435a:	639c                	flw	fa5,0(a5)
8000435c:	6722                	flw	fa4,8(sp)
8000435e:	08f777d3          	fsub.s	fa5,fa4,fa5
80004362:	ec3e                	fsw	fa5,24(sp)

    if (theta_delta > MCL_PI) {
80004364:	6762                	flw	fa4,24(sp)
80004366:	800037b7          	lui	a5,0x80003
8000436a:	1707a787          	flw	fa5,368(a5) # 80003170 <.LC6>
8000436e:	a0e797d3          	flt.s	a5,fa5,fa4
80004372:	e391                	bnez	a5,80004376 <.L94>
80004374:	a811                	j	80004388 <.L97>

80004376 <.L94>:
        theta_delta -= (2.0f * MCL_PI);
80004376:	6762                	flw	fa4,24(sp)
80004378:	800037b7          	lui	a5,0x80003
8000437c:	1747a787          	flw	fa5,372(a5) # 80003174 <.LC7>
80004380:	08f777d3          	fsub.s	fa5,fa4,fa5
80004384:	ec3e                	fsw	fa5,24(sp)
80004386:	a015                	j	800043aa <.L88>

80004388 <.L97>:
    } else if (theta_delta < -MCL_PI) {
80004388:	6762                	flw	fa4,24(sp)
8000438a:	800037b7          	lui	a5,0x80003
8000438e:	1787a787          	flw	fa5,376(a5) # 80003178 <.LC8>
80004392:	a0f717d3          	flt.s	a5,fa4,fa5
80004396:	e391                	bnez	a5,8000439a <.L95>
80004398:	a809                	j	800043aa <.L88>

8000439a <.L95>:
        theta_delta += (2.0f * MCL_PI);
8000439a:	6762                	flw	fa4,24(sp)
8000439c:	800037b7          	lui	a5,0x80003
800043a0:	1747a787          	flw	fa5,372(a5) # 80003174 <.LC7>
800043a4:	00f777d3          	fadd.s	fa5,fa4,fa5
800043a8:	ec3e                	fsw	fa5,24(sp)

800043aa <.L88>:
    }
    motor_position_rad += theta_delta; 
800043aa:	8841a707          	flw	fa4,-1916(gp) # 1200084 <motor_position_rad>
800043ae:	67e2                	flw	fa5,24(sp)
800043b0:	00f777d3          	fadd.s	fa5,fa4,fa5
800043b4:	88f1a227          	fsw	fa5,-1916(gp) # 1200084 <motor_position_rad>

    mt->ts_sigma += dt;
800043b8:	47b2                	lw	a5,12(sp)
800043ba:	67d8                	flw	fa4,12(a5)
800043bc:	6792                	flw	fa5,4(sp)
800043be:	00f777d3          	fadd.s	fa5,fa4,fa5
800043c2:	47b2                	lw	a5,12(sp)
800043c4:	e7dc                	fsw	fa5,12(a5)
    mt->theta_sigma += theta_delta;
800043c6:	47b2                	lw	a5,12(sp)
800043c8:	6798                	flw	fa4,8(a5)
800043ca:	67e2                	flw	fa5,24(sp)
800043cc:	00f777d3          	fadd.s	fa5,fa4,fa5
800043d0:	47b2                	lw	a5,12(sp)
800043d2:	e79c                	fsw	fa5,8(a5)
    
    if (current_theta != mt->theta_last) {
800043d4:	47b2                	lw	a5,12(sp)
800043d6:	639c                	flw	fa5,0(a5)
800043d8:	6722                	flw	fa4,8(sp)
800043da:	a0f727d3          	feq.s	a5,fa4,fa5
800043de:	ef99                	bnez	a5,800043fc <.L90>
        current_speed = mt->theta_sigma / mt->ts_sigma;
800043e0:	47b2                	lw	a5,12(sp)
800043e2:	6798                	flw	fa4,8(a5)
800043e4:	47b2                	lw	a5,12(sp)
800043e6:	67dc                	flw	fa5,12(a5)
800043e8:	18f777d3          	fdiv.s	fa5,fa4,fa5
800043ec:	ee3e                	fsw	fa5,28(sp)
        mt->ts_sigma = 0.0f;
800043ee:	47b2                	lw	a5,12(sp)
800043f0:	0007a623          	sw	zero,12(a5)
        mt->theta_sigma = 0.0f;
800043f4:	47b2                	lw	a5,12(sp)
800043f6:	0007a423          	sw	zero,8(a5)
800043fa:	a02d                	j	80004424 <.L91>

800043fc <.L90>:
    } else {
        current_speed = mt->speed_last;
800043fc:	47b2                	lw	a5,12(sp)
800043fe:	63dc                	flw	fa5,4(a5)
80004400:	ee3e                	fsw	fa5,28(sp)
        if (mt->ts_sigma > 0.05f) { 
80004402:	47b2                	lw	a5,12(sp)
80004404:	67d8                	flw	fa4,12(a5)
80004406:	800037b7          	lui	a5,0x80003
8000440a:	17c7a787          	flw	fa5,380(a5) # 8000317c <.LC9>
8000440e:	a0e797d3          	flt.s	a5,fa5,fa4
80004412:	e391                	bnez	a5,80004416 <.L96>
80004414:	a801                	j	80004424 <.L91>

80004416 <.L96>:
            current_speed = 0.0f;
80004416:	ce02                	sw	zero,28(sp)
            mt->ts_sigma = 0.0f;
80004418:	47b2                	lw	a5,12(sp)
8000441a:	0007a623          	sw	zero,12(a5)
            mt->theta_sigma = 0.0f;
8000441e:	47b2                	lw	a5,12(sp)
80004420:	0007a423          	sw	zero,8(a5)

80004424 <.L91>:
        }
    }
    mt->speed_last = current_speed;
80004424:	47b2                	lw	a5,12(sp)
80004426:	67f2                	flw	fa5,28(sp)
80004428:	e3dc                	fsw	fa5,4(a5)
    mt->theta_last = current_theta;
8000442a:	47b2                	lw	a5,12(sp)
8000442c:	67a2                	flw	fa5,8(sp)
8000442e:	e39c                	fsw	fa5,0(a5)
    return current_speed;
80004430:	67f2                	flw	fa5,28(sp)
}
80004432:	20f78553          	fmv.s	fa0,fa5
80004436:	6105                	addi	sp,sp,32
80004438:	8082                	ret

Disassembly of section .text._clean_up:

8000443a <_clean_up>:
#define MAIN_ENTRY main
#endif
extern int MAIN_ENTRY(void);

__attribute__((weak)) void _clean_up(void)
{
8000443a:	7139                	addi	sp,sp,-64

8000443c <.LBB18>:
 * @brief   Disable IRQ from interrupt controller
 *
 */
ATTR_ALWAYS_INLINE static inline void disable_irq_from_intc(void)
{
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
8000443c:	28b01793          	bseti	a5,zero,0xb
80004440:	3047b073          	csrc	mie,a5
}
80004444:	0001                	nop
80004446:	da02                	sw	zero,52(sp)
80004448:	d802                	sw	zero,48(sp)
8000444a:	e40007b7          	lui	a5,0xe4000
8000444e:	d63e                	sw	a5,44(sp)
80004450:	57d2                	lw	a5,52(sp)
80004452:	d43e                	sw	a5,40(sp)
80004454:	57c2                	lw	a5,48(sp)
80004456:	d23e                	sw	a5,36(sp)

80004458 <.LBB20>:
                                                           uint32_t target,
                                                           uint32_t threshold)
{
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
            HPM_PLIC_THRESHOLD_OFFSET +
            (target << HPM_PLIC_THRESHOLD_SHIFT_PER_TARGET));
80004458:	57a2                	lw	a5,40(sp)
8000445a:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_THRESHOLD_OFFSET +
8000445e:	57b2                	lw	a5,44(sp)
80004460:	973e                	add	a4,a4,a5
80004462:	002007b7          	lui	a5,0x200
80004466:	97ba                	add	a5,a5,a4
    volatile uint32_t *threshold_ptr = (volatile uint32_t *)(base +
80004468:	d03e                	sw	a5,32(sp)
    *threshold_ptr = threshold;
8000446a:	5782                	lw	a5,32(sp)
8000446c:	5712                	lw	a4,36(sp)
8000446e:	c398                	sw	a4,0(a5)
}
80004470:	0001                	nop

80004472 <.LBE22>:
 * @param[in] threshold Threshold of IRQ can be serviced
 */
ATTR_ALWAYS_INLINE static inline void intc_set_threshold(uint32_t target, uint32_t threshold)
{
    __plic_set_threshold(HPM_PLIC_BASE, target, threshold);
}
80004472:	0001                	nop

80004474 <.LBB24>:
    /* clean up plic, it will help while debugging */
    disable_irq_from_intc();
    intc_m_set_threshold(0);
    for (uint32_t irq = 0; irq < 128; irq++) {
80004474:	de02                	sw	zero,60(sp)
80004476:	a82d                	j	800044b0 <.L2>

80004478 <.L3>:
80004478:	ce02                	sw	zero,28(sp)
8000447a:	57f2                	lw	a5,60(sp)
8000447c:	cc3e                	sw	a5,24(sp)
8000447e:	e40007b7          	lui	a5,0xe4000
80004482:	ca3e                	sw	a5,20(sp)
80004484:	47f2                	lw	a5,28(sp)
80004486:	c83e                	sw	a5,16(sp)
80004488:	47e2                	lw	a5,24(sp)
8000448a:	c63e                	sw	a5,12(sp)

8000448c <.LBB25>:
                                                          uint32_t target,
                                                          uint32_t irq)
{
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
            HPM_PLIC_CLAIM_OFFSET +
            (target << HPM_PLIC_CLAIM_SHIFT_PER_TARGET));
8000448c:	47c2                	lw	a5,16(sp)
8000448e:	00c79713          	slli	a4,a5,0xc
            HPM_PLIC_CLAIM_OFFSET +
80004492:	47d2                	lw	a5,20(sp)
80004494:	973e                	add	a4,a4,a5
80004496:	002007b7          	lui	a5,0x200
8000449a:	0791                	addi	a5,a5,4 # 200004 <adc_buff+0x4>
8000449c:	97ba                	add	a5,a5,a4
    volatile uint32_t *claim_addr = (volatile uint32_t *)(base +
8000449e:	c43e                	sw	a5,8(sp)
    *claim_addr = irq;
800044a0:	47a2                	lw	a5,8(sp)
800044a2:	4732                	lw	a4,12(sp)
800044a4:	c398                	sw	a4,0(a5)
}
800044a6:	0001                	nop

800044a8 <.LBE27>:
 *
 */
ATTR_ALWAYS_INLINE static inline void intc_complete_irq(uint32_t target, uint32_t irq)
{
    __plic_complete_irq(HPM_PLIC_BASE, target, irq);
}
800044a8:	0001                	nop

800044aa <.LBE25>:
800044aa:	57f2                	lw	a5,60(sp)
800044ac:	0785                	addi	a5,a5,1
800044ae:	de3e                	sw	a5,60(sp)

800044b0 <.L2>:
800044b0:	5772                	lw	a4,60(sp)
800044b2:	07f00793          	li	a5,127
800044b6:	fce7f1e3          	bgeu	a5,a4,80004478 <.L3>

800044ba <.LBB29>:
        intc_m_complete_irq(irq);
    }
    /* clear any bits left in plic enable register */
    for (uint32_t i = 0; i < 4; i++) {
800044ba:	dc02                	sw	zero,56(sp)
800044bc:	a821                	j	800044d4 <.L4>

800044be <.L5>:
        *(volatile uint32_t *)(HPM_PLIC_BASE + HPM_PLIC_ENABLE_OFFSET + (i << 2)) = 0;
800044be:	57e2                	lw	a5,56(sp)
800044c0:	00279713          	slli	a4,a5,0x2
800044c4:	e40027b7          	lui	a5,0xe4002
800044c8:	97ba                	add	a5,a5,a4
800044ca:	0007a023          	sw	zero,0(a5) # e4002000 <__FLASH_segment_end__+0x63002000>
    for (uint32_t i = 0; i < 4; i++) {
800044ce:	57e2                	lw	a5,56(sp)
800044d0:	0785                	addi	a5,a5,1
800044d2:	dc3e                	sw	a5,56(sp)

800044d4 <.L4>:
800044d4:	5762                	lw	a4,56(sp)
800044d6:	478d                	li	a5,3
800044d8:	fee7f3e3          	bgeu	a5,a4,800044be <.L5>

800044dc <.LBE29>:
    }
}
800044dc:	0001                	nop
800044de:	0001                	nop
800044e0:	6121                	addi	sp,sp,64
800044e2:	8082                	ret

Disassembly of section .text.syscall_handler:

800044e4 <syscall_handler>:
__attribute__((weak)) void swi_isr(void)
{
}

__attribute__((weak)) void syscall_handler(long n, long a0, long a1, long a2, long a3)
{
800044e4:	1101                	addi	sp,sp,-32
800044e6:	ce2a                	sw	a0,28(sp)
800044e8:	cc2e                	sw	a1,24(sp)
800044ea:	ca32                	sw	a2,20(sp)
800044ec:	c836                	sw	a3,16(sp)
800044ee:	c63a                	sw	a4,12(sp)
    (void) n;
    (void) a0;
    (void) a1;
    (void) a2;
    (void) a3;
}
800044f0:	0001                	nop
800044f2:	6105                	addi	sp,sp,32
800044f4:	8082                	ret

Disassembly of section .text.system_init:

800044f6 <system_init>:
#endif
    __plic_set_feature(HPM_PLIC_BASE, plic_feature);
}

__attribute__((weak)) void system_init(void)
{
800044f6:	7179                	addi	sp,sp,-48
800044f8:	d606                	sw	ra,44(sp)

800044fa <.LBB16>:
#ifndef CONFIG_NOT_ENALBE_ACCESS_TO_CYCLE_CSR
    uint32_t mcounteren = read_csr(CSR_MCOUNTEREN);
800044fa:	306027f3          	csrr	a5,mcounteren
800044fe:	ce3e                	sw	a5,28(sp)
80004500:	47f2                	lw	a5,28(sp)

80004502 <.LBE16>:
80004502:	cc3e                	sw	a5,24(sp)
    write_csr(CSR_MCOUNTEREN, mcounteren | 1); /* Enable MCYCLE */
80004504:	47e2                	lw	a5,24(sp)
80004506:	0017e793          	ori	a5,a5,1
8000450a:	30679073          	csrw	mcounteren,a5
8000450e:	47a1                	li	a5,8
80004510:	c83e                	sw	a5,16(sp)

80004512 <.LBB17>:
    return read_clear_csr(CSR_MSTATUS, mask);
80004512:	c602                	sw	zero,12(sp)
80004514:	47c2                	lw	a5,16(sp)
80004516:	3007b7f3          	csrrc	a5,mstatus,a5
8000451a:	c63e                	sw	a5,12(sp)
8000451c:	47b2                	lw	a5,12(sp)

8000451e <.LBE19>:
8000451e:	0001                	nop

80004520 <.LBB20>:
    clear_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
80004520:	28b01793          	bseti	a5,zero,0xb
80004524:	3047b073          	csrc	mie,a5
}
80004528:	0001                	nop

8000452a <.LBE20>:
    disable_irq_from_intc();
#ifdef USE_S_MODE_IRQ
    disable_s_irq_from_intc();
#endif

    enable_plic_feature();
8000452a:	288030ef          	jal	800077b2 <enable_plic_feature>

8000452e <.LBB22>:
    set_csr(CSR_MIE, CSR_MIE_MEIE_MASK);
8000452e:	28b01793          	bseti	a5,zero,0xb
80004532:	3047a073          	csrs	mie,a5
}
80004536:	0001                	nop
80004538:	47a1                	li	a5,8
8000453a:	ca3e                	sw	a5,20(sp)

8000453c <.LBB24>:
    set_csr(CSR_MSTATUS, mask);
8000453c:	47d2                	lw	a5,20(sp)
8000453e:	3007a073          	csrs	mstatus,a5
}
80004542:	0001                	nop

80004544 <.LBE24>:
#endif

#if defined(CONFIG_ENABLE_BPOR_RETENTION) && CONFIG_ENABLE_BPOR_RETENTION
    bpor_enable_reg_value_retention(HPM_BPOR);
#endif
}
80004544:	0001                	nop
80004546:	50b2                	lw	ra,44(sp)
80004548:	6145                	addi	sp,sp,48
8000454a:	8082                	ret

Disassembly of section .text.sysctl_resource_target_is_busy:

8000454c <sysctl_resource_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] resource target resource index
 * @return true if target resource is busy
 */
static inline bool sysctl_resource_target_is_busy(SYSCTL_Type *ptr, sysctl_resource_t resource)
{
8000454c:	1141                	addi	sp,sp,-16
8000454e:	c62a                	sw	a0,12(sp)
80004550:	87ae                	mv	a5,a1
80004552:	00f11523          	sh	a5,10(sp)
    return ptr->RESOURCE[resource] & SYSCTL_RESOURCE_LOC_BUSY_MASK;
80004556:	00a15783          	lhu	a5,10(sp)
8000455a:	4732                	lw	a4,12(sp)
8000455c:	078a                	slli	a5,a5,0x2
8000455e:	97ba                	add	a5,a5,a4
80004560:	4398                	lw	a4,0(a5)
80004562:	400007b7          	lui	a5,0x40000
80004566:	8ff9                	and	a5,a5,a4
80004568:	00f037b3          	snez	a5,a5
8000456c:	0ff7f793          	zext.b	a5,a5
}
80004570:	853e                	mv	a0,a5
80004572:	0141                	addi	sp,sp,16
80004574:	8082                	ret

Disassembly of section .text.sysctl_config_clock:

80004576 <sysctl_config_clock>:
    }
    return status_success;
}

hpm_stat_t sysctl_config_clock(SYSCTL_Type *ptr, clock_node_t node_index, clock_source_t source, uint32_t divide_by)
{
80004576:	7179                	addi	sp,sp,-48
80004578:	d606                	sw	ra,44(sp)
8000457a:	c62a                	sw	a0,12(sp)
8000457c:	87ae                	mv	a5,a1
8000457e:	8732                	mv	a4,a2
80004580:	c236                	sw	a3,4(sp)
80004582:	00f105a3          	sb	a5,11(sp)
80004586:	87ba                	mv	a5,a4
80004588:	00f10523          	sb	a5,10(sp)
    uint32_t node = (uint32_t) node_index;
8000458c:	00b14783          	lbu	a5,11(sp)
80004590:	ce3e                	sw	a5,28(sp)
    if (node >= clock_node_adc_start) {
80004592:	4772                	lw	a4,28(sp)
80004594:	04800793          	li	a5,72
80004598:	00e7f463          	bgeu	a5,a4,800045a0 <.L103>
        return status_invalid_argument;
8000459c:	4789                	li	a5,2
8000459e:	a095                	j	80004602 <.L104>

800045a0 <.L103>:
    }

    if (source >= clock_source_general_source_end) {
800045a0:	00a14703          	lbu	a4,10(sp)
800045a4:	479d                	li	a5,7
800045a6:	00e7f463          	bgeu	a5,a4,800045ae <.L105>
        return status_invalid_argument;
800045aa:	4789                	li	a5,2
800045ac:	a899                	j	80004602 <.L104>

800045ae <.L105>:
    }
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
800045ae:	4732                	lw	a4,12(sp)
800045b0:	47f2                	lw	a5,28(sp)
800045b2:	60078793          	addi	a5,a5,1536 # 40000600 <_extram_size+0x3e000600>
800045b6:	078a                	slli	a5,a5,0x2
800045b8:	97ba                	add	a5,a5,a4
800045ba:	439c                	lw	a5,0(a5)
800045bc:	8007f713          	andi	a4,a5,-2048
        (SYSCTL_CLOCK_MUX_SET(source) | SYSCTL_CLOCK_DIV_SET(divide_by - 1));
800045c0:	00a14783          	lbu	a5,10(sp)
800045c4:	07a2                	slli	a5,a5,0x8
800045c6:	7007f693          	andi	a3,a5,1792
800045ca:	4792                	lw	a5,4(sp)
800045cc:	17fd                	addi	a5,a5,-1
800045ce:	0ff7f793          	zext.b	a5,a5
800045d2:	8fd5                	or	a5,a5,a3
    ptr->CLOCK[node] = (ptr->CLOCK[node] & ~(SYSCTL_CLOCK_MUX_MASK | SYSCTL_CLOCK_DIV_MASK)) |
800045d4:	8f5d                	or	a4,a4,a5
800045d6:	46b2                	lw	a3,12(sp)
800045d8:	47f2                	lw	a5,28(sp)
800045da:	60078793          	addi	a5,a5,1536
800045de:	078a                	slli	a5,a5,0x2
800045e0:	97b6                	add	a5,a5,a3
800045e2:	c398                	sw	a4,0(a5)
    while (sysctl_clock_target_is_busy(ptr, node)) {
800045e4:	0001                	nop

800045e6 <.L106>:
800045e6:	45f2                	lw	a1,28(sp)
800045e8:	4532                	lw	a0,12(sp)
800045ea:	1f4030ef          	jal	800077de <sysctl_clock_target_is_busy>
800045ee:	87aa                	mv	a5,a0
800045f0:	fbfd                	bnez	a5,800045e6 <.L106>
    }
    if ((node == clock_node_cpu0) || (node == clock_node_cpu1)) {
800045f2:	47f2                	lw	a5,28(sp)
800045f4:	c789                	beqz	a5,800045fe <.L107>
800045f6:	4772                	lw	a4,28(sp)
800045f8:	4789                	li	a5,2
800045fa:	00f71363          	bne	a4,a5,80004600 <.L108>

800045fe <.L107>:
        clock_update_core_clock();
800045fe:	268d                	jal	80004960 <clock_update_core_clock>

80004600 <.L108>:
    }
    return status_success;
80004600:	4781                	li	a5,0

80004602 <.L104>:
}
80004602:	853e                	mv	a0,a5
80004604:	50b2                	lw	ra,44(sp)
80004606:	6145                	addi	sp,sp,48
80004608:	8082                	ret

Disassembly of section .text.hpm_csr_get_core_cycle:

8000460a <hpm_csr_get_core_cycle>:
 *          - in user mode if the device supports M/U mode
 *
 * @return CSR cycle value in 64-bit
 */
static inline uint64_t hpm_csr_get_core_cycle(void)
{
8000460a:	7179                	addi	sp,sp,-48

8000460c <.LBB2>:
    uint64_t result;
    uint32_t resultl_first = read_csr(CSR_CYCLE);
8000460c:	c0002f73          	rdcycle	t5
80004610:	d27a                	sw	t5,36(sp)
80004612:	5f12                	lw	t5,36(sp)

80004614 <.LBE2>:
80004614:	d07a                	sw	t5,32(sp)

80004616 <.LBB3>:
    uint32_t resulth = read_csr(CSR_CYCLEH);
80004616:	c8002f73          	rdcycleh	t5
8000461a:	ce7a                	sw	t5,28(sp)
8000461c:	4f72                	lw	t5,28(sp)

8000461e <.LBE3>:
8000461e:	cc7a                	sw	t5,24(sp)

80004620 <.LBB4>:
    uint32_t resultl_second = read_csr(CSR_CYCLE);
80004620:	c0002f73          	rdcycle	t5
80004624:	ca7a                	sw	t5,20(sp)
80004626:	4f52                	lw	t5,20(sp)

80004628 <.LBE4>:
80004628:	c87a                	sw	t5,16(sp)
    if (resultl_first < resultl_second) {
8000462a:	5f82                	lw	t6,32(sp)
8000462c:	4f42                	lw	t5,16(sp)
8000462e:	03eff263          	bgeu	t6,t5,80004652 <.L2>
        result = ((uint64_t)resulth << 32) | resultl_first; /* if CYCLE didn't roll over, return the value directly */
80004632:	47e2                	lw	a5,24(sp)
80004634:	8e3e                	mv	t3,a5
80004636:	4e81                	li	t4,0
80004638:	000e1693          	slli	a3,t3,0x0
8000463c:	4601                	li	a2,0
8000463e:	5782                	lw	a5,32(sp)
80004640:	883e                	mv	a6,a5
80004642:	4881                	li	a7,0
80004644:	010667b3          	or	a5,a2,a6
80004648:	d43e                	sw	a5,40(sp)
8000464a:	0116e7b3          	or	a5,a3,a7
8000464e:	d63e                	sw	a5,44(sp)
80004650:	a025                	j	80004678 <.L3>

80004652 <.L2>:
    } else {
        resulth = read_csr(CSR_CYCLEH);
80004652:	c80026f3          	rdcycleh	a3
80004656:	c636                	sw	a3,12(sp)
80004658:	46b2                	lw	a3,12(sp)

8000465a <.LBE5>:
8000465a:	cc36                	sw	a3,24(sp)
        result = ((uint64_t)resulth << 32) | resultl_second; /* if CYCLE rolled over, need to get the CYCLEH again */
8000465c:	46e2                	lw	a3,24(sp)
8000465e:	8336                	mv	t1,a3
80004660:	4381                	li	t2,0
80004662:	00031793          	slli	a5,t1,0x0
80004666:	4701                	li	a4,0
80004668:	46c2                	lw	a3,16(sp)
8000466a:	8536                	mv	a0,a3
8000466c:	4581                	li	a1,0
8000466e:	00a766b3          	or	a3,a4,a0
80004672:	d436                	sw	a3,40(sp)
80004674:	8fcd                	or	a5,a5,a1
80004676:	d63e                	sw	a5,44(sp)

80004678 <.L3>:
    }
    return result;
80004678:	5722                	lw	a4,40(sp)
8000467a:	57b2                	lw	a5,44(sp)
 }
8000467c:	853a                	mv	a0,a4
8000467e:	85be                	mv	a1,a5
80004680:	6145                	addi	sp,sp,48
80004682:	8082                	ret

Disassembly of section .text.get_frequency_for_source:

80004684 <get_frequency_for_source>:
    }
    return clk_freq;
}

uint32_t get_frequency_for_source(clock_source_t source)
{
80004684:	7179                	addi	sp,sp,-48
80004686:	d606                	sw	ra,44(sp)
80004688:	87aa                	mv	a5,a0
8000468a:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
8000468e:	ce02                	sw	zero,28(sp)
    switch (source) {
80004690:	00f14783          	lbu	a5,15(sp)
80004694:	471d                	li	a4,7
80004696:	08f76963          	bltu	a4,a5,80004728 <.L35>
8000469a:	00279713          	slli	a4,a5,0x2
8000469e:	800037b7          	lui	a5,0x80003
800046a2:	21878793          	addi	a5,a5,536 # 80003218 <.L37>
800046a6:	97ba                	add	a5,a5,a4
800046a8:	439c                	lw	a5,0(a5)
800046aa:	8782                	jr	a5

800046ac <.L44>:
    case clock_source_osc0_clk0:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
800046ac:	016e37b7          	lui	a5,0x16e3
800046b0:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
800046b4:	ce3e                	sw	a5,28(sp)
        break;
800046b6:	a89d                	j	8000472c <.L45>

800046b8 <.L43>:
    case clock_source_pll0_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk0);
800046b8:	4601                	li	a2,0
800046ba:	4581                	li	a1,0
800046bc:	f40c0537          	lui	a0,0xf40c0
800046c0:	666040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
800046c4:	ce2a                	sw	a0,28(sp)
        break;
800046c6:	a09d                	j	8000472c <.L45>

800046c8 <.L42>:
    case clock_source_pll0_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll0, pllctlv2_clk1);
800046c8:	4605                	li	a2,1
800046ca:	4581                	li	a1,0
800046cc:	f40c0537          	lui	a0,0xf40c0
800046d0:	656040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
800046d4:	ce2a                	sw	a0,28(sp)
        break;
800046d6:	a899                	j	8000472c <.L45>

800046d8 <.L41>:
    case clock_source_pll1_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk0);
800046d8:	4601                	li	a2,0
800046da:	4585                	li	a1,1
800046dc:	f40c0537          	lui	a0,0xf40c0
800046e0:	646040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
800046e4:	ce2a                	sw	a0,28(sp)
        break;
800046e6:	a099                	j	8000472c <.L45>

800046e8 <.L40>:
    case clock_source_pll1_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk1);
800046e8:	4605                	li	a2,1
800046ea:	4585                	li	a1,1
800046ec:	f40c0537          	lui	a0,0xf40c0
800046f0:	636040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
800046f4:	ce2a                	sw	a0,28(sp)
        break;
800046f6:	a81d                	j	8000472c <.L45>

800046f8 <.L39>:
    case clock_source_pll1_clk2:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll1, pllctlv2_clk2);
800046f8:	4609                	li	a2,2
800046fa:	4585                	li	a1,1
800046fc:	f40c0537          	lui	a0,0xf40c0
80004700:	626040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004704:	ce2a                	sw	a0,28(sp)
        break;
80004706:	a01d                	j	8000472c <.L45>

80004708 <.L38>:
    case clock_source_pll2_clk0:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk0);
80004708:	4601                	li	a2,0
8000470a:	4589                	li	a1,2
8000470c:	f40c0537          	lui	a0,0xf40c0
80004710:	616040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004714:	ce2a                	sw	a0,28(sp)
        break;
80004716:	a819                	j	8000472c <.L45>

80004718 <.L36>:
    case clock_source_pll2_clk1:
        clk_freq = pllctlv2_get_pll_postdiv_freq_in_hz(HPM_PLLCTLV2, pllctlv2_pll2, pllctlv2_clk1);
80004718:	4605                	li	a2,1
8000471a:	4589                	li	a1,2
8000471c:	f40c0537          	lui	a0,0xf40c0
80004720:	606040ef          	jal	80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>
80004724:	ce2a                	sw	a0,28(sp)
        break;
80004726:	a019                	j	8000472c <.L45>

80004728 <.L35>:
    default:
        clk_freq = 0UL;
80004728:	ce02                	sw	zero,28(sp)
        break;
8000472a:	0001                	nop

8000472c <.L45>:
    }

    return clk_freq;
8000472c:	47f2                	lw	a5,28(sp)
}
8000472e:	853e                	mv	a0,a5
80004730:	50b2                	lw	ra,44(sp)
80004732:	6145                	addi	sp,sp,48
80004734:	8082                	ret

Disassembly of section .text.get_frequency_for_ip_in_common_group:

80004736 <get_frequency_for_ip_in_common_group>:

static uint32_t get_frequency_for_ip_in_common_group(clock_node_t node)
{
80004736:	7139                	addi	sp,sp,-64
80004738:	de06                	sw	ra,60(sp)
8000473a:	87aa                	mv	a5,a0
8000473c:	00f107a3          	sb	a5,15(sp)
    uint32_t clk_freq = 0UL;
80004740:	d602                	sw	zero,44(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(node);
80004742:	00f14783          	lbu	a5,15(sp)
80004746:	d43e                	sw	a5,40(sp)

    if (node_or_instance < clock_node_end) {
80004748:	5722                	lw	a4,40(sp)
8000474a:	04e00793          	li	a5,78
8000474e:	04e7e563          	bltu	a5,a4,80004798 <.L48>

80004752 <.LBB6>:
        uint32_t clk_node = (uint32_t) node_or_instance;
80004752:	57a2                	lw	a5,40(sp)
80004754:	d23e                	sw	a5,36(sp)

        uint32_t clk_div = 1UL + SYSCTL_CLOCK_DIV_GET(HPM_SYSCTL->CLOCK[clk_node]);
80004756:	f4000737          	lui	a4,0xf4000
8000475a:	5792                	lw	a5,36(sp)
8000475c:	60078793          	addi	a5,a5,1536
80004760:	078a                	slli	a5,a5,0x2
80004762:	97ba                	add	a5,a5,a4
80004764:	439c                	lw	a5,0(a5)
80004766:	0ff7f793          	zext.b	a5,a5
8000476a:	0785                	addi	a5,a5,1
8000476c:	d03e                	sw	a5,32(sp)
        clock_source_t clk_mux = (clock_source_t) SYSCTL_CLOCK_MUX_GET(HPM_SYSCTL->CLOCK[clk_node]);
8000476e:	f4000737          	lui	a4,0xf4000
80004772:	5792                	lw	a5,36(sp)
80004774:	60078793          	addi	a5,a5,1536
80004778:	078a                	slli	a5,a5,0x2
8000477a:	97ba                	add	a5,a5,a4
8000477c:	439c                	lw	a5,0(a5)
8000477e:	83a1                	srli	a5,a5,0x8
80004780:	8b9d                	andi	a5,a5,7
80004782:	00f10fa3          	sb	a5,31(sp)
        clk_freq = get_frequency_for_source(clk_mux) / clk_div;
80004786:	01f14783          	lbu	a5,31(sp)
8000478a:	853e                	mv	a0,a5
8000478c:	3de5                	jal	80004684 <get_frequency_for_source>
8000478e:	872a                	mv	a4,a0
80004790:	5782                	lw	a5,32(sp)
80004792:	02f757b3          	divu	a5,a4,a5
80004796:	d63e                	sw	a5,44(sp)

80004798 <.L48>:
    }
    return clk_freq;
80004798:	57b2                	lw	a5,44(sp)
}
8000479a:	853e                	mv	a0,a5
8000479c:	50f2                	lw	ra,60(sp)
8000479e:	6121                	addi	sp,sp,64
800047a0:	8082                	ret

Disassembly of section .text.get_frequency_for_i2s:

800047a2 <get_frequency_for_i2s>:
    }
    return clk_freq;
}

static uint32_t get_frequency_for_i2s(uint32_t instance)
{
800047a2:	7179                	addi	sp,sp,-48
800047a4:	d606                	sw	ra,44(sp)
800047a6:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
800047a8:	ce02                	sw	zero,28(sp)
    clock_node_t node;
    uint32_t mux_in_reg;

    if (instance < I2S_INSTANCE_NUM) {
800047aa:	4732                	lw	a4,12(sp)
800047ac:	4785                	li	a5,1
800047ae:	04e7e763          	bltu	a5,a4,800047fc <.L56>
        mux_in_reg = SYSCTL_I2SCLK_MUX_GET(HPM_SYSCTL->I2SCLK[instance]);
800047b2:	f4000737          	lui	a4,0xf4000
800047b6:	47b2                	lw	a5,12(sp)
800047b8:	70478793          	addi	a5,a5,1796
800047bc:	078a                	slli	a5,a5,0x2
800047be:	97ba                	add	a5,a5,a4
800047c0:	439c                	lw	a5,0(a5)
800047c2:	83a1                	srli	a5,a5,0x8
800047c4:	8b85                	andi	a5,a5,1
800047c6:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg == 0) {
800047c8:	47d2                	lw	a5,20(sp)
800047ca:	eb89                	bnez	a5,800047dc <.L57>
            node = clock_node_aud0 + instance;
800047cc:	47b2                	lw	a5,12(sp)
800047ce:	0ff7f793          	zext.b	a5,a5
800047d2:	03578793          	addi	a5,a5,53
800047d6:	00f10da3          	sb	a5,27(sp)
800047da:	a821                	j	800047f2 <.L58>

800047dc <.L57>:
        } else if (instance == 0) {
800047dc:	47b2                	lw	a5,12(sp)
800047de:	e791                	bnez	a5,800047ea <.L59>
            node = clock_node_aud1;
800047e0:	03600793          	li	a5,54
800047e4:	00f10da3          	sb	a5,27(sp)
800047e8:	a029                	j	800047f2 <.L58>

800047ea <.L59>:
        } else {
            node = clock_node_aud0;
800047ea:	03500793          	li	a5,53
800047ee:	00f10da3          	sb	a5,27(sp)

800047f2 <.L58>:
        }
        clk_freq = get_frequency_for_ip_in_common_group(node);
800047f2:	01b14783          	lbu	a5,27(sp)
800047f6:	853e                	mv	a0,a5
800047f8:	3f3d                	jal	80004736 <get_frequency_for_ip_in_common_group>
800047fa:	ce2a                	sw	a0,28(sp)

800047fc <.L56>:
    }

    return clk_freq;
800047fc:	47f2                	lw	a5,28(sp)
}
800047fe:	853e                	mv	a0,a5
80004800:	50b2                	lw	ra,44(sp)
80004802:	6145                	addi	sp,sp,48
80004804:	8082                	ret

Disassembly of section .text.clock_set_adc_source:

80004806 <clock_set_adc_source>:
    }
    return clk_divider;
}

hpm_stat_t clock_set_adc_source(clock_name_t clock_name, clk_src_t src)
{
80004806:	1101                	addi	sp,sp,-32
80004808:	c62a                	sw	a0,12(sp)
8000480a:	87ae                	mv	a5,a1
8000480c:	00f105a3          	sb	a5,11(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80004810:	47b2                	lw	a5,12(sp)
80004812:	83a1                	srli	a5,a5,0x8
80004814:	0ff7f793          	zext.b	a5,a5
80004818:	ce3e                	sw	a5,28(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
8000481a:	47b2                	lw	a5,12(sp)
8000481c:	0ff7f793          	zext.b	a5,a5
80004820:	cc3e                	sw	a5,24(sp)

    if ((clk_src_type != CLK_SRC_GROUP_ADC) || (node_or_instance >= ADC_INSTANCE_NUM)) {
80004822:	4772                	lw	a4,28(sp)
80004824:	4785                	li	a5,1
80004826:	00f71663          	bne	a4,a5,80004832 <.L107>
8000482a:	4762                	lw	a4,24(sp)
8000482c:	478d                	li	a5,3
8000482e:	00e7f663          	bgeu	a5,a4,8000483a <.L108>

80004832 <.L107>:
        return status_clk_invalid;
80004832:	6795                	lui	a5,0x5
80004834:	5f278793          	addi	a5,a5,1522 # 55f2 <__HEAPSIZE__+0x15f2>
80004838:	a899                	j	8000488e <.L109>

8000483a <.L108>:
    }

    if ((src < clk_adc_src_ana0) || (src > clk_adc_src_ahb0)) {
8000483a:	00b14703          	lbu	a4,11(sp)
8000483e:	47bd                	li	a5,15
80004840:	00e7f763          	bgeu	a5,a4,8000484e <.L110>
80004844:	00b14703          	lbu	a4,11(sp)
80004848:	47c5                	li	a5,17
8000484a:	00e7f663          	bgeu	a5,a4,80004856 <.L111>

8000484e <.L110>:
        return status_clk_src_invalid;
8000484e:	6795                	lui	a5,0x5
80004850:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
80004854:	a82d                	j	8000488e <.L109>

80004856 <.L111>:
    }

    uint32_t clk_src_index = GET_CLK_SRC_INDEX(src);
80004856:	00b14783          	lbu	a5,11(sp)
8000485a:	8bbd                	andi	a5,a5,15
8000485c:	ca3e                	sw	a5,20(sp)
    HPM_SYSCTL->ADCCLK[node_or_instance] =
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
8000485e:	f4000737          	lui	a4,0xf4000
80004862:	47e2                	lw	a5,24(sp)
80004864:	70078793          	addi	a5,a5,1792
80004868:	078a                	slli	a5,a5,0x2
8000486a:	97ba                	add	a5,a5,a4
8000486c:	439c                	lw	a5,0(a5)
8000486e:	eff7f713          	andi	a4,a5,-257
80004872:	47d2                	lw	a5,20(sp)
80004874:	07a2                	slli	a5,a5,0x8
80004876:	1007f793          	andi	a5,a5,256
    HPM_SYSCTL->ADCCLK[node_or_instance] =
8000487a:	f40006b7          	lui	a3,0xf4000
            (HPM_SYSCTL->ADCCLK[node_or_instance] & ~SYSCTL_ADCCLK_MUX_MASK) | SYSCTL_ADCCLK_MUX_SET(clk_src_index);
8000487e:	8f5d                	or	a4,a4,a5
    HPM_SYSCTL->ADCCLK[node_or_instance] =
80004880:	47e2                	lw	a5,24(sp)
80004882:	70078793          	addi	a5,a5,1792
80004886:	078a                	slli	a5,a5,0x2
80004888:	97b6                	add	a5,a5,a3
8000488a:	c398                	sw	a4,0(a5)

    return status_success;
8000488c:	4781                	li	a5,0

8000488e <.L109>:
}
8000488e:	853e                	mv	a0,a5
80004890:	6105                	addi	sp,sp,32
80004892:	8082                	ret

Disassembly of section .text.clock_add_to_group:

80004894 <clock_add_to_group>:
{
    switch_ip_clock(clock_name, CLOCK_OFF);
}

void clock_add_to_group(clock_name_t clock_name, uint32_t group)
{
80004894:	7179                	addi	sp,sp,-48
80004896:	d606                	sw	ra,44(sp)
80004898:	c62a                	sw	a0,12(sp)
8000489a:	c42e                	sw	a1,8(sp)
    uint32_t resource = GET_CLK_RESOURCE_FROM_NAME(clock_name);
8000489c:	47b2                	lw	a5,12(sp)
8000489e:	83c1                	srli	a5,a5,0x10
800048a0:	ce3e                	sw	a5,28(sp)

    if (resource < sysctl_resource_end) {
800048a2:	4772                	lw	a4,28(sp)
800048a4:	17b00793          	li	a5,379
800048a8:	00e7ef63          	bltu	a5,a4,800048c6 <.L155>
        sysctl_enable_group_resource(HPM_SYSCTL, group, resource, true);
800048ac:	47a2                	lw	a5,8(sp)
800048ae:	0ff7f793          	zext.b	a5,a5
800048b2:	4772                	lw	a4,28(sp)
800048b4:	08074733          	zext.h	a4,a4
800048b8:	4685                	li	a3,1
800048ba:	863a                	mv	a2,a4
800048bc:	85be                	mv	a1,a5
800048be:	f4000537          	lui	a0,0xf4000
800048c2:	745020ef          	jal	80007806 <sysctl_enable_group_resource>

800048c6 <.L155>:
    }
}
800048c6:	0001                	nop
800048c8:	50b2                	lw	ra,44(sp)
800048ca:	6145                	addi	sp,sp,48
800048cc:	8082                	ret

Disassembly of section .text.clock_cpu_delay_ms:

800048ce <clock_cpu_delay_ms>:
    while (hpm_csr_get_core_cycle() < expected_ticks) {
    }
}

void clock_cpu_delay_ms(uint32_t ms)
{
800048ce:	715d                	addi	sp,sp,-80
800048d0:	c686                	sw	ra,76(sp)
800048d2:	c4a2                	sw	s0,72(sp)
800048d4:	c2a6                	sw	s1,68(sp)
800048d6:	c0ca                	sw	s2,64(sp)
800048d8:	de4e                	sw	s3,60(sp)
800048da:	dc52                	sw	s4,56(sp)
800048dc:	da56                	sw	s5,52(sp)
800048de:	d85a                	sw	s6,48(sp)
800048e0:	d65e                	sw	s7,44(sp)
800048e2:	c62a                	sw	a0,12(sp)
    uint64_t expected_ticks = hpm_csr_get_core_cycle() + (uint64_t)clock_get_core_clock_ticks_per_ms() * (uint64_t)ms;
800048e4:	331d                	jal	8000460a <hpm_csr_get_core_cycle>
800048e6:	8b2a                	mv	s6,a0
800048e8:	8bae                	mv	s7,a1
800048ea:	322030ef          	jal	80007c0c <clock_get_core_clock_ticks_per_ms>
800048ee:	87aa                	mv	a5,a0
800048f0:	8a3e                	mv	s4,a5
800048f2:	4a81                	li	s5,0
800048f4:	47b2                	lw	a5,12(sp)
800048f6:	893e                	mv	s2,a5
800048f8:	4981                	li	s3,0
800048fa:	032a8733          	mul	a4,s5,s2
800048fe:	034987b3          	mul	a5,s3,s4
80004902:	97ba                	add	a5,a5,a4
80004904:	032a0733          	mul	a4,s4,s2
80004908:	032a34b3          	mulhu	s1,s4,s2
8000490c:	843a                	mv	s0,a4
8000490e:	97a6                	add	a5,a5,s1
80004910:	84be                	mv	s1,a5
80004912:	008b0733          	add	a4,s6,s0
80004916:	86ba                	mv	a3,a4
80004918:	0166b6b3          	sltu	a3,a3,s6
8000491c:	009b87b3          	add	a5,s7,s1
80004920:	96be                	add	a3,a3,a5
80004922:	87b6                	mv	a5,a3
80004924:	cc3a                	sw	a4,24(sp)
80004926:	ce3e                	sw	a5,28(sp)
    while (hpm_csr_get_core_cycle() < expected_ticks) {
80004928:	0001                	nop

8000492a <.L179>:
8000492a:	31c5                	jal	8000460a <hpm_csr_get_core_cycle>
8000492c:	872a                	mv	a4,a0
8000492e:	87ae                	mv	a5,a1
80004930:	46f2                	lw	a3,28(sp)
80004932:	863e                	mv	a2,a5
80004934:	fed66be3          	bltu	a2,a3,8000492a <.L179>
80004938:	46f2                	lw	a3,28(sp)
8000493a:	863e                	mv	a2,a5
8000493c:	00c69663          	bne	a3,a2,80004948 <.L181>
80004940:	46e2                	lw	a3,24(sp)
80004942:	87ba                	mv	a5,a4
80004944:	fed7e3e3          	bltu	a5,a3,8000492a <.L179>

80004948 <.L181>:
    }
}
80004948:	0001                	nop
8000494a:	40b6                	lw	ra,76(sp)
8000494c:	4426                	lw	s0,72(sp)
8000494e:	4496                	lw	s1,68(sp)
80004950:	4906                	lw	s2,64(sp)
80004952:	59f2                	lw	s3,60(sp)
80004954:	5a62                	lw	s4,56(sp)
80004956:	5ad2                	lw	s5,52(sp)
80004958:	5b42                	lw	s6,48(sp)
8000495a:	5bb2                	lw	s7,44(sp)
8000495c:	6161                	addi	sp,sp,80
8000495e:	8082                	ret

Disassembly of section .text.clock_update_core_clock:

80004960 <clock_update_core_clock>:

void clock_update_core_clock(void)
{
80004960:	1101                	addi	sp,sp,-32
80004962:	ce06                	sw	ra,28(sp)

80004964 <.LBB14>:
    uint32_t hart_id = read_csr(CSR_MHARTID);
80004964:	f14027f3          	csrr	a5,mhartid
80004968:	c63e                	sw	a5,12(sp)
8000496a:	47b2                	lw	a5,12(sp)

8000496c <.LBE14>:
8000496c:	c43e                	sw	a5,8(sp)
    clock_name_t cpu_clk_name = (hart_id == 1U) ? clock_cpu1 : clock_cpu0;
8000496e:	4722                	lw	a4,8(sp)
80004970:	4785                	li	a5,1
80004972:	00f71663          	bne	a4,a5,8000497e <.L183>
80004976:	000807b7          	lui	a5,0x80
8000497a:	0789                	addi	a5,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
8000497c:	a011                	j	80004980 <.L184>

8000497e <.L183>:
8000497e:	4781                	li	a5,0

80004980 <.L184>:
80004980:	c23e                	sw	a5,4(sp)
    hpm_core_clock = clock_get_frequency(cpu_clk_name);
80004982:	4512                	lw	a0,4(sp)
80004984:	7ab020ef          	jal	8000792e <clock_get_frequency>
80004988:	872a                	mv	a4,a0
8000498a:	88e1a423          	sw	a4,-1912(gp) # 1200088 <hpm_core_clock>
}
8000498e:	0001                	nop
80004990:	40f2                	lw	ra,28(sp)
80004992:	6105                	addi	sp,sp,32
80004994:	8082                	ret

Disassembly of section .text.l1c_op:

80004996 <l1c_op>:
                                             assert(address % HPM_L1C_CACHELINE_SIZE == 0); \
                                             assert(size % HPM_L1C_CACHELINE_SIZE == 0); \
                                        } while (0)

static void l1c_op(uint8_t opcode, uint32_t address, uint32_t size)
{
80004996:	7179                	addi	sp,sp,-48
80004998:	d622                	sw	s0,44(sp)
8000499a:	87aa                	mv	a5,a0
8000499c:	c42e                	sw	a1,8(sp)
8000499e:	c232                	sw	a2,4(sp)
800049a0:	00f107a3          	sb	a5,15(sp)
        l1c_cctl_address_cmd(opcode, address + i * HPM_L1C_CACHELINE_SIZE);
        tmp += HPM_L1C_CACHELINE_SIZE;
    }
#else
    register uint32_t next_address;
    next_address = address;
800049a4:	4422                	lw	s0,8(sp)
800049a6:	ce22                	sw	s0,28(sp)

800049a8 <.LBB41>:
    (uint32_t)(((x) << HPM_MCCTLBEGINADDR_WAY_SHIFT) & HPM_MCCTLBEGINADDR_WAY_MASK)

/* send IX command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_address(uint32_t address)
{
    write_csr(CSR_MCCTLBEGINADDR, address);
800049a8:	47f2                	lw	a5,28(sp)
800049aa:	7cb79073          	csrw	0x7cb,a5
}
800049ae:	0001                	nop

800049b0 <.LBE41>:
    l1c_cctl_address(next_address);
    while ((next_address < (address + size)) && (next_address >= address)) {
800049b0:	a005                	j	800049d0 <.L2>

800049b2 <.L5>:
800049b2:	00f14783          	lbu	a5,15(sp)
800049b6:	00f10ba3          	sb	a5,23(sp)

800049ba <.LBB43>:

/* send command */
ATTR_ALWAYS_INLINE static inline void l1c_cctl_cmd(uint8_t cmd)
{
    write_csr(CSR_MCCTLCOMMAND, cmd);
800049ba:	01714783          	lbu	a5,23(sp)
800049be:	7cc79073          	csrw	0x7cc,a5
}
800049c2:	0001                	nop

800049c4 <.LBB45>:

ATTR_ALWAYS_INLINE static inline uint32_t l1c_cctl_get_address(void)
{
    return read_csr(CSR_MCCTLBEGINADDR);
800049c4:	7cb027f3          	csrr	a5,0x7cb
800049c8:	cc3e                	sw	a5,24(sp)
800049ca:	47e2                	lw	a5,24(sp)

800049cc <.LBE47>:
800049cc:	0001                	nop

800049ce <.LBE45>:
        l1c_cctl_cmd(opcode);
        next_address = l1c_cctl_get_address();
800049ce:	843e                	mv	s0,a5

800049d0 <.L2>:
    while ((next_address < (address + size)) && (next_address >= address)) {
800049d0:	4722                	lw	a4,8(sp)
800049d2:	4792                	lw	a5,4(sp)
800049d4:	97ba                	add	a5,a5,a4
800049d6:	00f47563          	bgeu	s0,a5,800049e0 <.L6>
800049da:	47a2                	lw	a5,8(sp)
800049dc:	fcf47be3          	bgeu	s0,a5,800049b2 <.L5>

800049e0 <.L6>:
    }
#endif
}
800049e0:	0001                	nop
800049e2:	5432                	lw	s0,44(sp)
800049e4:	6145                	addi	sp,sp,48
800049e6:	8082                	ret

Disassembly of section .text.l1c_dc_enable:

800049e8 <l1c_dc_enable>:

void l1c_dc_enable(void)
{
800049e8:	1101                	addi	sp,sp,-32
800049ea:	ce06                	sw	ra,28(sp)

800049ec <.LBB48>:
    return read_csr(CSR_MCACHE_CTL);
800049ec:	7ca027f3          	csrr	a5,0x7ca
800049f0:	c63e                	sw	a5,12(sp)
800049f2:	47b2                	lw	a5,12(sp)

800049f4 <.LBE52>:
800049f4:	0001                	nop

800049f6 <.LBE50>:
    return l1c_get_control() & HPM_MCACHE_CTL_DC_EN_MASK;
800049f6:	8b89                	andi	a5,a5,2
800049f8:	00f037b3          	snez	a5,a5
800049fc:	0ff7f793          	zext.b	a5,a5

80004a00 <.LBE48>:
    if (!l1c_dc_is_enabled()) {
80004a00:	0017c793          	xori	a5,a5,1
80004a04:	0ff7f793          	zext.b	a5,a5
80004a08:	c791                	beqz	a5,80004a14 <.L11>
#ifdef L1C_DC_DISABLE_WRITEAROUND_ON_ENABLE
        l1c_dc_disable_writearound();
#else
        l1c_dc_enable_writearound();
80004a0a:	2861                	jal	80004aa2 <l1c_dc_enable_writearound>
#endif
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DPREF_EN_MASK | HPM_MCACHE_CTL_DC_EN_MASK);
80004a0c:	40200793          	li	a5,1026
80004a10:	7ca7a073          	csrs	0x7ca,a5

80004a14 <.L11>:
    }
}
80004a14:	0001                	nop
80004a16:	40f2                	lw	ra,28(sp)
80004a18:	6105                	addi	sp,sp,32
80004a1a:	8082                	ret

Disassembly of section .text.l1c_ic_enable:

80004a1c <l1c_ic_enable>:
        clear_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_EN_MASK);
    }
}

void l1c_ic_enable(void)
{
80004a1c:	1141                	addi	sp,sp,-16

80004a1e <.LBB58>:
    return read_csr(CSR_MCACHE_CTL);
80004a1e:	7ca027f3          	csrr	a5,0x7ca
80004a22:	c63e                	sw	a5,12(sp)
80004a24:	47b2                	lw	a5,12(sp)

80004a26 <.LBE62>:
80004a26:	0001                	nop

80004a28 <.LBE60>:
    return l1c_get_control() & HPM_MCACHE_CTL_IC_EN_MASK;
80004a28:	8b85                	andi	a5,a5,1
80004a2a:	00f037b3          	snez	a5,a5
80004a2e:	0ff7f793          	zext.b	a5,a5

80004a32 <.LBE58>:
    if (!l1c_ic_is_enabled()) {
80004a32:	0017c793          	xori	a5,a5,1
80004a36:	0ff7f793          	zext.b	a5,a5
80004a3a:	c789                	beqz	a5,80004a44 <.L21>
        set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_IPREF_EN_MASK
80004a3c:	30100793          	li	a5,769
80004a40:	7ca7a073          	csrs	0x7ca,a5

80004a44 <.L21>:
                              | HPM_MCACHE_CTL_CCTL_SUEN_MASK
                              | HPM_MCACHE_CTL_IC_EN_MASK);
    }
}
80004a44:	0001                	nop
80004a46:	0141                	addi	sp,sp,16
80004a48:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate:

80004a4a <l1c_dc_invalidate>:
    ASSERT_ADDR_SIZE(address, size);
    l1c_op(HPM_L1C_CCTL_CMD_L1D_VA_UNLOCK, address, size);
}

void l1c_dc_invalidate(uint32_t address, uint32_t size)
{
80004a4a:	1101                	addi	sp,sp,-32
80004a4c:	ce06                	sw	ra,28(sp)
80004a4e:	c62a                	sw	a0,12(sp)
80004a50:	c42e                	sw	a1,8(sp)
    ASSERT_ADDR_SIZE(address, size);
80004a52:	47b2                	lw	a5,12(sp)
80004a54:	03f7f793          	andi	a5,a5,63
80004a58:	cf89                	beqz	a5,80004a72 <.L38>
80004a5a:	06900613          	li	a2,105
80004a5e:	800037b7          	lui	a5,0x80003
80004a62:	51c78593          	addi	a1,a5,1308 # 8000351c <.LC0>
80004a66:	800037b7          	lui	a5,0x80003
80004a6a:	55c78513          	addi	a0,a5,1372 # 8000355c <.LC1>
80004a6e:	0b0010ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

80004a72 <.L38>:
80004a72:	47a2                	lw	a5,8(sp)
80004a74:	03f7f793          	andi	a5,a5,63
80004a78:	cf89                	beqz	a5,80004a92 <.L39>
80004a7a:	06900613          	li	a2,105
80004a7e:	800037b7          	lui	a5,0x80003
80004a82:	51c78593          	addi	a1,a5,1308 # 8000351c <.LC0>
80004a86:	800037b7          	lui	a5,0x80003
80004a8a:	58478513          	addi	a0,a5,1412 # 80003584 <.LC2>
80004a8e:	090010ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

80004a92 <.L39>:
    l1c_op(HPM_L1C_CCTL_CMD_L1D_VA_INVAL, address, size);
80004a92:	4622                	lw	a2,8(sp)
80004a94:	45b2                	lw	a1,12(sp)
80004a96:	4501                	li	a0,0
80004a98:	3dfd                	jal	80004996 <l1c_op>
}
80004a9a:	0001                	nop
80004a9c:	40f2                	lw	ra,28(sp)
80004a9e:	6105                	addi	sp,sp,32
80004aa0:	8082                	ret

Disassembly of section .text.l1c_dc_enable_writearound:

80004aa2 <l1c_dc_enable_writearound>:
    l1c_op(HPM_L1C_CCTL_CMD_L1I_VA_UNLOCK, address, size);
}

void l1c_dc_enable_writearound(void)
{
    set_csr(CSR_MCACHE_CTL, HPM_MCACHE_CTL_DC_WAROUND_MASK);
80004aa2:	6799                	lui	a5,0x6
80004aa4:	7ca7a073          	csrs	0x7ca,a5
}
80004aa8:	0001                	nop
80004aaa:	8082                	ret

Disassembly of section .text.sysctl_clock_set_preset:

80004aac <sysctl_clock_set_preset>:
 *
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] preset preset
 */
static inline void sysctl_clock_set_preset(SYSCTL_Type *ptr, sysctl_preset_t preset)
{
80004aac:	1141                	addi	sp,sp,-16
80004aae:	c62a                	sw	a0,12(sp)
80004ab0:	87ae                	mv	a5,a1
80004ab2:	00f105a3          	sb	a5,11(sp)
    ptr->GLOBAL00 = (ptr->GLOBAL00 & ~SYSCTL_GLOBAL00_MUX_MASK) | SYSCTL_GLOBAL00_MUX_SET(preset);
80004ab6:	4732                	lw	a4,12(sp)
80004ab8:	6789                	lui	a5,0x2
80004aba:	97ba                	add	a5,a5,a4
80004abc:	439c                	lw	a5,0(a5)
80004abe:	f007f713          	andi	a4,a5,-256
80004ac2:	00b14783          	lbu	a5,11(sp)
80004ac6:	8f5d                	or	a4,a4,a5
80004ac8:	46b2                	lw	a3,12(sp)
80004aca:	6789                	lui	a5,0x2
80004acc:	97b6                	add	a5,a5,a3
80004ace:	c398                	sw	a4,0(a5)
}
80004ad0:	0001                	nop
80004ad2:	0141                	addi	sp,sp,16
80004ad4:	8082                	ret

Disassembly of section .text.pllctlv2_xtal_set_rampup_time:

80004ad6 <pllctlv2_xtal_set_rampup_time>:
 * @param [in] ptr Base address of the PLLCTLV2 peripheral
 * @param [in] rc24m_cycles Number of RC24M clock cycles for the ramp-up period
 * @note The ramp-up time affects how quickly the crystal oscillator reaches stable operation
 */
static inline void pllctlv2_xtal_set_rampup_time(PLLCTLV2_Type *ptr, uint32_t rc24m_cycles)
{
80004ad6:	1141                	addi	sp,sp,-16
80004ad8:	c62a                	sw	a0,12(sp)
80004ada:	c42e                	sw	a1,8(sp)
    ptr->XTAL = (ptr->XTAL & ~PLLCTLV2_XTAL_RAMP_TIME_MASK) | PLLCTLV2_XTAL_RAMP_TIME_SET(rc24m_cycles);
80004adc:	47b2                	lw	a5,12(sp)
80004ade:	4398                	lw	a4,0(a5)
80004ae0:	fff007b7          	lui	a5,0xfff00
80004ae4:	8f7d                	and	a4,a4,a5
80004ae6:	46a2                	lw	a3,8(sp)
80004ae8:	001007b7          	lui	a5,0x100
80004aec:	17fd                	addi	a5,a5,-1 # fffff <__AXI_SRAM_segment_size__+0x7ffff>
80004aee:	8ff5                	and	a5,a5,a3
80004af0:	8f5d                	or	a4,a4,a5
80004af2:	47b2                	lw	a5,12(sp)
80004af4:	c398                	sw	a4,0(a5)
}
80004af6:	0001                	nop
80004af8:	0141                	addi	sp,sp,16
80004afa:	8082                	ret

Disassembly of section .text.board_print_banner:

80004afc <board_print_banner>:
    init_uart_pins(ptr);
    board_init_uart_clock(ptr);
}

void board_print_banner(void)
{
80004afc:	d8010113          	addi	sp,sp,-640
80004b00:	26112e23          	sw	ra,636(sp)
    const uint8_t banner[] = { "\n\
80004b04:	800037b7          	lui	a5,0x80003
80004b08:	6b078713          	addi	a4,a5,1712 # 800036b0 <.LC14>
80004b0c:	878a                	mv	a5,sp
80004b0e:	86ba                	mv	a3,a4
80004b10:	26f00713          	li	a4,623
80004b14:	863a                	mv	a2,a4
80004b16:	85b6                	mv	a1,a3
80004b18:	853e                	mv	a0,a5
80004b1a:	396010ef          	jal	80005eb0 <memcpy>
\\__|  \\__|\\__|      \\__|     \\__|\\__| \\_______|\\__|       \\______/\n\
----------------------------------------------------------------------\n" };
#ifdef SDK_VERSION_STRING
    printf("hpm_sdk: %s\n", SDK_VERSION_STRING);
#endif
    printf("%s", banner);
80004b1e:	878a                	mv	a5,sp
80004b20:	85be                	mv	a1,a5
80004b22:	800037b7          	lui	a5,0x80003
80004b26:	6ac78513          	addi	a0,a5,1708 # 800036ac <.LC15>
80004b2a:	69a010ef          	jal	800061c4 <printf>
}
80004b2e:	0001                	nop
80004b30:	27c12083          	lw	ra,636(sp)
80004b34:	28010113          	addi	sp,sp,640
80004b38:	8082                	ret

Disassembly of section .text.board_init_clock:

80004b3a <board_init_clock>:

    pmp_config(&pmp_entry[0], index);
}

void board_init_clock(void)
{
80004b3a:	1101                	addi	sp,sp,-32
80004b3c:	ce06                	sw	ra,28(sp)
    uint32_t cpu0_freq = clock_get_frequency(clock_cpu0);
80004b3e:	4501                	li	a0,0
80004b40:	5ef020ef          	jal	8000792e <clock_get_frequency>
80004b44:	c62a                	sw	a0,12(sp)
    if (cpu0_freq == PLLCTL_SOC_PLL_REFCLK_FREQ) {
80004b46:	4732                	lw	a4,12(sp)
80004b48:	016e37b7          	lui	a5,0x16e3
80004b4c:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80004b50:	00f71d63          	bne	a4,a5,80004b6a <.L134>
        /* Configure the External OSC ramp-up time: ~9ms */
        pllctlv2_xtal_set_rampup_time(HPM_PLLCTLV2, 32ul * 1000ul * 9u);
80004b54:	000467b7          	lui	a5,0x46
80004b58:	50078593          	addi	a1,a5,1280 # 46500 <__DLM_segment_size__+0x6500>
80004b5c:	f40c0537          	lui	a0,0xf40c0
80004b60:	3f9d                	jal	80004ad6 <pllctlv2_xtal_set_rampup_time>

        /* select clock setting preset1 */
        sysctl_clock_set_preset(HPM_SYSCTL, 2);
80004b62:	4589                	li	a1,2
80004b64:	f4000537          	lui	a0,0xf4000
80004b68:	3791                	jal	80004aac <sysctl_clock_set_preset>

80004b6a <.L134>:
    }
    /* Add Clocks to group 0 */
    clock_add_to_group(clock_cpu0, 0);
80004b6a:	4581                	li	a1,0
80004b6c:	4501                	li	a0,0
80004b6e:	331d                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_mchtmr0, 0);
80004b70:	4581                	li	a1,0
80004b72:	010607b7          	lui	a5,0x1060
80004b76:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004b7a:	3b29                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_ahb0, 0);
80004b7c:	4581                	li	a1,0
80004b7e:	010007b7          	lui	a5,0x1000
80004b82:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80004b86:	3339                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_axif, 0);
80004b88:	4581                	li	a1,0
80004b8a:	77c1                	lui	a5,0xffff0
80004b8c:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80004b90:	3311                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_axis, 0);
80004b92:	4581                	li	a1,0
80004b94:	010107b7          	lui	a5,0x1010
80004b98:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80004b9c:	39e5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_axic, 0);
80004b9e:	4581                	li	a1,0
80004ba0:	010207b7          	lui	a5,0x1020
80004ba4:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
80004ba8:	31f5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_axin, 0);
80004baa:	4581                	li	a1,0
80004bac:	010307b7          	lui	a5,0x1030
80004bb0:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
80004bb4:	31c5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_rom0, 0);
80004bb6:	4581                	li	a1,0
80004bb8:	010407b7          	lui	a5,0x1040
80004bbc:	60678513          	addi	a0,a5,1542 # 1040606 <_flash_size+0x40606>
80004bc0:	39d1                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_xpi0, 0);
80004bc2:	4581                	li	a1,0
80004bc4:	016f07b7          	lui	a5,0x16f0
80004bc8:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
80004bcc:	31e1                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_lmm0, 0);
80004bce:	4581                	li	a1,0
80004bd0:	010517b7          	lui	a5,0x1051
80004bd4:	b0078513          	addi	a0,a5,-1280 # 1050b00 <_flash_size+0x50b00>
80004bd8:	3975                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_lmm1, 0);
80004bda:	4581                	li	a1,0
80004bdc:	010517b7          	lui	a5,0x1051
80004be0:	c0078513          	addi	a0,a5,-1024 # 1050c00 <_flash_size+0x50c00>
80004be4:	3945                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_ram0, 0);
80004be6:	4581                	li	a1,0
80004be8:	017107b7          	lui	a5,0x1710
80004bec:	50078513          	addi	a0,a5,1280 # 1710500 <__SHARE_RAM_segment_end__+0x410500>
80004bf0:	3155                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_ram1, 0);
80004bf2:	4581                	li	a1,0
80004bf4:	017207b7          	lui	a5,0x1720
80004bf8:	50178513          	addi	a0,a5,1281 # 1720501 <__SHARE_RAM_segment_end__+0x420501>
80004bfc:	3961                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_hdma, 0);
80004bfe:	4581                	li	a1,0
80004c00:	013b07b7          	lui	a5,0x13b0
80004c04:	40078513          	addi	a0,a5,1024 # 13b0400 <__SHARE_RAM_segment_end__+0xb0400>
80004c08:	3171                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_xdma, 0);
80004c0a:	4581                	li	a1,0
80004c0c:	017307b7          	lui	a5,0x1730
80004c10:	60478513          	addi	a0,a5,1540 # 1730604 <__SHARE_RAM_segment_end__+0x430604>
80004c14:	3141                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_gpio, 0);
80004c16:	4581                	li	a1,0
80004c18:	013907b7          	lui	a5,0x1390
80004c1c:	40078513          	addi	a0,a5,1024 # 1390400 <__SHARE_RAM_segment_end__+0x90400>
80004c20:	3995                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_ptpc, 0);
80004c22:	4581                	li	a1,0
80004c24:	015107b7          	lui	a5,0x1510
80004c28:	40078513          	addi	a0,a5,1024 # 1510400 <__SHARE_RAM_segment_end__+0x210400>
80004c2c:	31a5                	jal	80004894 <clock_add_to_group>
    /* Motor Related */
    clock_add_to_group(clock_qei0, 0);
80004c2e:	4581                	li	a1,0
80004c30:	015207b7          	lui	a5,0x1520
80004c34:	40078513          	addi	a0,a5,1024 # 1520400 <__SHARE_RAM_segment_end__+0x220400>
80004c38:	39b1                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qei1, 0);
80004c3a:	4581                	li	a1,0
80004c3c:	015307b7          	lui	a5,0x1530
80004c40:	40078513          	addi	a0,a5,1024 # 1530400 <__SHARE_RAM_segment_end__+0x230400>
80004c44:	3981                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qei2, 0);
80004c46:	4581                	li	a1,0
80004c48:	015407b7          	lui	a5,0x1540
80004c4c:	40078513          	addi	a0,a5,1024 # 1540400 <__SHARE_RAM_segment_end__+0x240400>
80004c50:	3191                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qei3, 0);
80004c52:	4581                	li	a1,0
80004c54:	015507b7          	lui	a5,0x1550
80004c58:	40078513          	addi	a0,a5,1024 # 1550400 <__SHARE_RAM_segment_end__+0x250400>
80004c5c:	3925                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qeo0, 0);
80004c5e:	4581                	li	a1,0
80004c60:	015607b7          	lui	a5,0x1560
80004c64:	40078513          	addi	a0,a5,1024 # 1560400 <__SHARE_RAM_segment_end__+0x260400>
80004c68:	3135                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qeo1, 0);
80004c6a:	4581                	li	a1,0
80004c6c:	015707b7          	lui	a5,0x1570
80004c70:	40078513          	addi	a0,a5,1024 # 1570400 <__SHARE_RAM_segment_end__+0x270400>
80004c74:	3105                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qeo2, 0);
80004c76:	4581                	li	a1,0
80004c78:	015807b7          	lui	a5,0x1580
80004c7c:	40078513          	addi	a0,a5,1024 # 1580400 <__SHARE_RAM_segment_end__+0x280400>
80004c80:	3911                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_qeo3, 0);
80004c82:	4581                	li	a1,0
80004c84:	015907b7          	lui	a5,0x1590
80004c88:	40078513          	addi	a0,a5,1024 # 1590400 <__SHARE_RAM_segment_end__+0x290400>
80004c8c:	3121                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_pwm0, 0);
80004c8e:	4581                	li	a1,0
80004c90:	015a07b7          	lui	a5,0x15a0
80004c94:	40078513          	addi	a0,a5,1024 # 15a0400 <__SHARE_RAM_segment_end__+0x2a0400>
80004c98:	3ef5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_pwm1, 0);
80004c9a:	4581                	li	a1,0
80004c9c:	015b07b7          	lui	a5,0x15b0
80004ca0:	40078513          	addi	a0,a5,1024 # 15b0400 <__SHARE_RAM_segment_end__+0x2b0400>
80004ca4:	3ec5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_pwm2, 0);
80004ca6:	4581                	li	a1,0
80004ca8:	015c07b7          	lui	a5,0x15c0
80004cac:	40078513          	addi	a0,a5,1024 # 15c0400 <__SHARE_RAM_segment_end__+0x2c0400>
80004cb0:	36d5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_pwm3, 0);
80004cb2:	4581                	li	a1,0
80004cb4:	015d07b7          	lui	a5,0x15d0
80004cb8:	40078513          	addi	a0,a5,1024 # 15d0400 <__SHARE_RAM_segment_end__+0x2d0400>
80004cbc:	3ee1                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_rdc0, 0);
80004cbe:	4581                	li	a1,0
80004cc0:	015e07b7          	lui	a5,0x15e0
80004cc4:	40078513          	addi	a0,a5,1024 # 15e0400 <__SHARE_RAM_segment_end__+0x2e0400>
80004cc8:	36f1                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_rdc1, 0);
80004cca:	4581                	li	a1,0
80004ccc:	015f07b7          	lui	a5,0x15f0
80004cd0:	40078513          	addi	a0,a5,1024 # 15f0400 <__SHARE_RAM_segment_end__+0x2f0400>
80004cd4:	36c1                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_plb0, 0);
80004cd6:	4581                	li	a1,0
80004cd8:	016207b7          	lui	a5,0x1620
80004cdc:	40078513          	addi	a0,a5,1024 # 1620400 <__SHARE_RAM_segment_end__+0x320400>
80004ce0:	3e55                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_sei0, 0);
80004ce2:	4581                	li	a1,0
80004ce4:	016307b7          	lui	a5,0x1630
80004ce8:	40078513          	addi	a0,a5,1024 # 1630400 <__SHARE_RAM_segment_end__+0x330400>
80004cec:	3665                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_mtg0, 0);
80004cee:	4581                	li	a1,0
80004cf0:	016407b7          	lui	a5,0x1640
80004cf4:	40078513          	addi	a0,a5,1024 # 1640400 <__SHARE_RAM_segment_end__+0x340400>
80004cf8:	3e71                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_mtg1, 0);
80004cfa:	4581                	li	a1,0
80004cfc:	016507b7          	lui	a5,0x1650
80004d00:	40078513          	addi	a0,a5,1024 # 1650400 <__SHARE_RAM_segment_end__+0x350400>
80004d04:	3e41                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_vsc0, 0);
80004d06:	4581                	li	a1,0
80004d08:	016607b7          	lui	a5,0x1660
80004d0c:	40078513          	addi	a0,a5,1024 # 1660400 <__SHARE_RAM_segment_end__+0x360400>
80004d10:	3651                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_vsc1, 0);
80004d12:	4581                	li	a1,0
80004d14:	016707b7          	lui	a5,0x1670
80004d18:	40078513          	addi	a0,a5,1024 # 1670400 <__SHARE_RAM_segment_end__+0x370400>
80004d1c:	3ea5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_clc0, 0);
80004d1e:	4581                	li	a1,0
80004d20:	016807b7          	lui	a5,0x1680
80004d24:	40078513          	addi	a0,a5,1024 # 1680400 <__SHARE_RAM_segment_end__+0x380400>
80004d28:	36b5                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_clc1, 0);
80004d2a:	4581                	li	a1,0
80004d2c:	016907b7          	lui	a5,0x1690
80004d30:	40078513          	addi	a0,a5,1024 # 1690400 <__SHARE_RAM_segment_end__+0x390400>
80004d34:	3685                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_emds, 0);
80004d36:	4581                	li	a1,0
80004d38:	016a07b7          	lui	a5,0x16a0
80004d3c:	40078513          	addi	a0,a5,1024 # 16a0400 <__SHARE_RAM_segment_end__+0x3a0400>
80004d40:	3e91                	jal	80004894 <clock_add_to_group>
    /* Connect Group0 to CPU0 */
    clock_connect_group_to_cpu(0, 0);
80004d42:	4581                	li	a1,0
80004d44:	4501                	li	a0,0
80004d46:	69b020ef          	jal	80007be0 <clock_connect_group_to_cpu>

    /* Add the CPU1 clock to Group1 */
    clock_add_to_group(clock_cpu1, 1);
80004d4a:	4585                	li	a1,1
80004d4c:	000807b7          	lui	a5,0x80
80004d50:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004d54:	3681                	jal	80004894 <clock_add_to_group>
    clock_add_to_group(clock_mchtmr1, 1);
80004d56:	4585                	li	a1,1
80004d58:	010807b7          	lui	a5,0x1080
80004d5c:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004d60:	3e15                	jal	80004894 <clock_add_to_group>
    /* Connect Group1 to CPU1 */
    clock_connect_group_to_cpu(1, 1);
80004d62:	4585                	li	a1,1
80004d64:	4505                	li	a0,1
80004d66:	67b020ef          	jal	80007be0 <clock_connect_group_to_cpu>

    /* Bump up DCDC voltage to 1275mv */
    pcfg_dcdc_set_voltage(HPM_PCFG, 1275);
80004d6a:	4fb00593          	li	a1,1275
80004d6e:	f4104537          	lui	a0,0xf4104
80004d72:	69c040ef          	jal	8000940e <pcfg_dcdc_set_voltage>
    pcfg_dcdc_switch_to_dcm_mode(HPM_PCFG);
80004d76:	f4104537          	lui	a0,0xf4104
80004d7a:	1d5000ef          	jal	8000574e <pcfg_dcdc_switch_to_dcm_mode>

    /* Set CPU clock to 600MHz */
    clock_set_source_divider(clock_cpu0, clk_src_pll0_clk0, 1);
80004d7e:	4605                	li	a2,1
80004d80:	4585                	li	a1,1
80004d82:	4501                	li	a0,0
80004d84:	575020ef          	jal	80007af8 <clock_set_source_divider>
    clock_set_source_divider(clock_cpu1, clk_src_pll0_clk0, 1);
80004d88:	4605                	li	a2,1
80004d8a:	4585                	li	a1,1
80004d8c:	000807b7          	lui	a5,0x80
80004d90:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80004d94:	565020ef          	jal	80007af8 <clock_set_source_divider>

    /* Configure mchtmr to 24MHz */
    clock_set_source_divider(clock_mchtmr0, clk_src_osc24m, 1);
80004d98:	4605                	li	a2,1
80004d9a:	4581                	li	a1,0
80004d9c:	010607b7          	lui	a5,0x1060
80004da0:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80004da4:	555020ef          	jal	80007af8 <clock_set_source_divider>
    clock_set_source_divider(clock_mchtmr1, clk_src_osc24m, 1);
80004da8:	4605                	li	a2,1
80004daa:	4581                	li	a1,0
80004dac:	010807b7          	lui	a5,0x1080
80004db0:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80004db4:	545020ef          	jal	80007af8 <clock_set_source_divider>

    clock_update_core_clock();
80004db8:	3665                	jal	80004960 <clock_update_core_clock>
}
80004dba:	0001                	nop
80004dbc:	40f2                	lw	ra,28(sp)
80004dbe:	6105                	addi	sp,sp,32
80004dc0:	8082                	ret

Disassembly of section .text.board_init_adc_clock:

80004dc2 <board_init_adc_clock>:
{
    init_adc16_pins();
}

uint32_t board_init_adc_clock(void *ptr, bool clk_src_bus)  /* motor system should be use clk_adc_src_ahb0 */
{
80004dc2:	7179                	addi	sp,sp,-48
80004dc4:	d606                	sw	ra,44(sp)
80004dc6:	c62a                	sw	a0,12(sp)
80004dc8:	87ae                	mv	a5,a1
80004dca:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80004dce:	ce02                	sw	zero,28(sp)

    if (ptr == (void *)HPM_ADC0) {
80004dd0:	4732                	lw	a4,12(sp)
80004dd2:	f01007b7          	lui	a5,0xf0100
80004dd6:	04f71763          	bne	a4,a5,80004e24 <.L159>
        clock_add_to_group(clock_adc0, 0);
80004dda:	4581                	li	a1,0
80004ddc:	013d07b7          	lui	a5,0x13d0
80004de0:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004de4:	3c45                	jal	80004894 <clock_add_to_group>
        if (clk_src_bus) {
80004de6:	00b14783          	lbu	a5,11(sp)
80004dea:	cb81                	beqz	a5,80004dfa <.L160>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ahb0);
80004dec:	45c5                	li	a1,17
80004dee:	013d07b7          	lui	a5,0x13d0
80004df2:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004df6:	3c01                	jal	80004806 <clock_set_adc_source>
80004df8:	a831                	j	80004e14 <.L161>

80004dfa <.L160>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc0, clk_adc_src_ana0);
80004dfa:	45c1                	li	a1,16
80004dfc:	013d07b7          	lui	a5,0x13d0
80004e00:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004e04:	3409                	jal	80004806 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004e06:	4611                	li	a2,4
80004e08:	458d                	li	a1,3
80004e0a:	77c1                	lui	a5,0xffff0
80004e0c:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004e10:	4e9020ef          	jal	80007af8 <clock_set_source_divider>

80004e14 <.L161>:
        }
        freq = clock_get_frequency(clock_adc0);
80004e14:	013d07b7          	lui	a5,0x13d0
80004e18:	10078513          	addi	a0,a5,256 # 13d0100 <__SHARE_RAM_segment_end__+0xd0100>
80004e1c:	313020ef          	jal	8000792e <clock_get_frequency>
80004e20:	ce2a                	sw	a0,28(sp)
80004e22:	a8f5                	j	80004f1e <.L162>

80004e24 <.L159>:
    } else if (ptr == (void *)HPM_ADC1) {
80004e24:	4732                	lw	a4,12(sp)
80004e26:	f01047b7          	lui	a5,0xf0104
80004e2a:	04f71763          	bne	a4,a5,80004e78 <.L163>
        clock_add_to_group(clock_adc1, 0);
80004e2e:	4581                	li	a1,0
80004e30:	013e07b7          	lui	a5,0x13e0
80004e34:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e38:	3cb1                	jal	80004894 <clock_add_to_group>
        if (clk_src_bus) {
80004e3a:	00b14783          	lbu	a5,11(sp)
80004e3e:	cb81                	beqz	a5,80004e4e <.L164>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ahb0);
80004e40:	45c5                	li	a1,17
80004e42:	013e07b7          	lui	a5,0x13e0
80004e46:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e4a:	3a75                	jal	80004806 <clock_set_adc_source>
80004e4c:	a831                	j	80004e68 <.L165>

80004e4e <.L164>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc1, clk_adc_src_ana1);
80004e4e:	45c1                	li	a1,16
80004e50:	013e07b7          	lui	a5,0x13e0
80004e54:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e58:	327d                	jal	80004806 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004e5a:	4611                	li	a2,4
80004e5c:	458d                	li	a1,3
80004e5e:	77c1                	lui	a5,0xffff0
80004e60:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004e64:	495020ef          	jal	80007af8 <clock_set_source_divider>

80004e68 <.L165>:
        }
        freq = clock_get_frequency(clock_adc1);
80004e68:	013e07b7          	lui	a5,0x13e0
80004e6c:	10178513          	addi	a0,a5,257 # 13e0101 <__SHARE_RAM_segment_end__+0xe0101>
80004e70:	2bf020ef          	jal	8000792e <clock_get_frequency>
80004e74:	ce2a                	sw	a0,28(sp)
80004e76:	a065                	j	80004f1e <.L162>

80004e78 <.L163>:
    } else if (ptr == (void *)HPM_ADC2) {
80004e78:	4732                	lw	a4,12(sp)
80004e7a:	f01087b7          	lui	a5,0xf0108
80004e7e:	04f71763          	bne	a4,a5,80004ecc <.L166>
        clock_add_to_group(clock_adc2, 0);
80004e82:	4581                	li	a1,0
80004e84:	013f07b7          	lui	a5,0x13f0
80004e88:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004e8c:	3421                	jal	80004894 <clock_add_to_group>
        if (clk_src_bus) {
80004e8e:	00b14783          	lbu	a5,11(sp)
80004e92:	cb81                	beqz	a5,80004ea2 <.L167>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ahb0);
80004e94:	45c5                	li	a1,17
80004e96:	013f07b7          	lui	a5,0x13f0
80004e9a:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004e9e:	32a5                	jal	80004806 <clock_set_adc_source>
80004ea0:	a831                	j	80004ebc <.L168>

80004ea2 <.L167>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc2, clk_adc_src_ana2);
80004ea2:	45c1                	li	a1,16
80004ea4:	013f07b7          	lui	a5,0x13f0
80004ea8:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004eac:	3aa9                	jal	80004806 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004eae:	4611                	li	a2,4
80004eb0:	458d                	li	a1,3
80004eb2:	77c1                	lui	a5,0xffff0
80004eb4:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004eb8:	441020ef          	jal	80007af8 <clock_set_source_divider>

80004ebc <.L168>:
        }
        freq = clock_get_frequency(clock_adc2);
80004ebc:	013f07b7          	lui	a5,0x13f0
80004ec0:	10278513          	addi	a0,a5,258 # 13f0102 <__SHARE_RAM_segment_end__+0xf0102>
80004ec4:	26b020ef          	jal	8000792e <clock_get_frequency>
80004ec8:	ce2a                	sw	a0,28(sp)
80004eca:	a891                	j	80004f1e <.L162>

80004ecc <.L166>:
    } else if (ptr == (void *)HPM_ADC3) {
80004ecc:	4732                	lw	a4,12(sp)
80004ece:	f010c7b7          	lui	a5,0xf010c
80004ed2:	04f71663          	bne	a4,a5,80004f1e <.L162>
        clock_add_to_group(clock_adc3, 0);
80004ed6:	4581                	li	a1,0
80004ed8:	014007b7          	lui	a5,0x1400
80004edc:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004ee0:	3a55                	jal	80004894 <clock_add_to_group>
        if (clk_src_bus) {
80004ee2:	00b14783          	lbu	a5,11(sp)
80004ee6:	cb81                	beqz	a5,80004ef6 <.L169>
            /* Configure the ADC clock from AHB (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ahb0);
80004ee8:	45c5                	li	a1,17
80004eea:	014007b7          	lui	a5,0x1400
80004eee:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004ef2:	3a11                	jal	80004806 <clock_set_adc_source>
80004ef4:	a831                	j	80004f10 <.L170>

80004ef6 <.L169>:
        } else {
            /* Configure the ADC clock from ANA (@200MHz by default)*/
            clock_set_adc_source(clock_adc3, clk_adc_src_ana3);
80004ef6:	45c1                	li	a1,16
80004ef8:	014007b7          	lui	a5,0x1400
80004efc:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004f00:	3219                	jal	80004806 <clock_set_adc_source>
            clock_set_source_divider(clock_ana0, clk_src_pll1_clk0, 4U);
80004f02:	4611                	li	a2,4
80004f04:	458d                	li	a1,3
80004f06:	77c1                	lui	a5,0xffff0
80004f08:	03178513          	addi	a0,a5,49 # ffff0031 <__AHB_SRAM_segment_end__+0xfde8031>
80004f0c:	3ed020ef          	jal	80007af8 <clock_set_source_divider>

80004f10 <.L170>:
        }
        freq = clock_get_frequency(clock_adc3);
80004f10:	014007b7          	lui	a5,0x1400
80004f14:	10378513          	addi	a0,a5,259 # 1400103 <__SHARE_RAM_segment_end__+0x100103>
80004f18:	217020ef          	jal	8000792e <clock_get_frequency>
80004f1c:	ce2a                	sw	a0,28(sp)

80004f1e <.L162>:
    } else {
        ;
    }

    return freq;
80004f1e:	47f2                	lw	a5,28(sp)
}
80004f20:	853e                	mv	a0,a5
80004f22:	50b2                	lw	ra,44(sp)
80004f24:	6145                	addi	sp,sp,48
80004f26:	8082                	ret

Disassembly of section .text.uart_init:

80004f28 <uart_init>:
    }
    return false;
}

hpm_stat_t uart_init(UART_Type *ptr, uart_config_t *config)
{
80004f28:	7179                	addi	sp,sp,-48
80004f2a:	d606                	sw	ra,44(sp)
80004f2c:	c62a                	sw	a0,12(sp)
80004f2e:	c42e                	sw	a1,8(sp)
    uint32_t tmp;
    uint8_t osc;
    uint16_t div;

    /* disable all interrupts */
    ptr->IER = 0;
80004f30:	47b2                	lw	a5,12(sp)
80004f32:	0207a223          	sw	zero,36(a5)
    /* Set DLAB to 1 */
    ptr->LCR |= UART_LCR_DLAB_MASK;
80004f36:	47b2                	lw	a5,12(sp)
80004f38:	57dc                	lw	a5,44(a5)
80004f3a:	0807e713          	ori	a4,a5,128
80004f3e:	47b2                	lw	a5,12(sp)
80004f40:	d7d8                	sw	a4,44(a5)

    if (!uart_calculate_baudrate(config->src_freq_in_hz, config->baudrate, &div, &osc)) {
80004f42:	47a2                	lw	a5,8(sp)
80004f44:	4398                	lw	a4,0(a5)
80004f46:	47a2                	lw	a5,8(sp)
80004f48:	43dc                	lw	a5,4(a5)
80004f4a:	01b10693          	addi	a3,sp,27
80004f4e:	0830                	addi	a2,sp,24
80004f50:	85be                	mv	a1,a5
80004f52:	853a                	mv	a0,a4
80004f54:	45a030ef          	jal	800083ae <uart_calculate_baudrate>
80004f58:	87aa                	mv	a5,a0
80004f5a:	0017c793          	xori	a5,a5,1
80004f5e:	0ff7f793          	zext.b	a5,a5
80004f62:	c781                	beqz	a5,80004f6a <.L27>
        return status_uart_no_suitable_baudrate_parameter_found;
80004f64:	3e900793          	li	a5,1001
80004f68:	a261                	j	800050f0 <.L44>

80004f6a <.L27>:
    }
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004f6a:	47b2                	lw	a5,12(sp)
80004f6c:	4bdc                	lw	a5,20(a5)
80004f6e:	fe07f713          	andi	a4,a5,-32
        | UART_OSCR_OSC_SET(osc);
80004f72:	01b14783          	lbu	a5,27(sp)
80004f76:	8bfd                	andi	a5,a5,31
80004f78:	8f5d                	or	a4,a4,a5
    ptr->OSCR = (ptr->OSCR & ~UART_OSCR_OSC_MASK)
80004f7a:	47b2                	lw	a5,12(sp)
80004f7c:	cbd8                	sw	a4,20(a5)
    ptr->DLL = UART_DLL_DLL_SET(div >> 0);
80004f7e:	01815783          	lhu	a5,24(sp)
80004f82:	0ff7f713          	zext.b	a4,a5
80004f86:	47b2                	lw	a5,12(sp)
80004f88:	d398                	sw	a4,32(a5)
    ptr->DLM = UART_DLM_DLM_SET(div >> 8);
80004f8a:	01815783          	lhu	a5,24(sp)
80004f8e:	83a1                	srli	a5,a5,0x8
80004f90:	0807c7b3          	zext.h	a5,a5
80004f94:	0ff7f713          	zext.b	a4,a5
80004f98:	47b2                	lw	a5,12(sp)
80004f9a:	d3d8                	sw	a4,36(a5)

    /* DLAB bit needs to be cleared once baudrate is configured */
    tmp = ptr->LCR & (~UART_LCR_DLAB_MASK);
80004f9c:	47b2                	lw	a5,12(sp)
80004f9e:	57dc                	lw	a5,44(a5)
80004fa0:	f7f7f793          	andi	a5,a5,-129
80004fa4:	ce3e                	sw	a5,28(sp)

    tmp &= ~(UART_LCR_SPS_MASK | UART_LCR_EPS_MASK | UART_LCR_PEN_MASK);
80004fa6:	47f2                	lw	a5,28(sp)
80004fa8:	fc77f793          	andi	a5,a5,-57
80004fac:	ce3e                	sw	a5,28(sp)
    switch (config->parity) {
80004fae:	47a2                	lw	a5,8(sp)
80004fb0:	00a7c783          	lbu	a5,10(a5)
80004fb4:	4711                	li	a4,4
80004fb6:	02f76f63          	bltu	a4,a5,80004ff4 <.L29>
80004fba:	00279713          	slli	a4,a5,0x2
80004fbe:	800037b7          	lui	a5,0x80003
80004fc2:	27078793          	addi	a5,a5,624 # 80003270 <.L31>
80004fc6:	97ba                	add	a5,a5,a4
80004fc8:	439c                	lw	a5,0(a5)
80004fca:	8782                	jr	a5

80004fcc <.L34>:
    case parity_none:
        break;
    case parity_odd:
        tmp |= UART_LCR_PEN_MASK;
80004fcc:	47f2                	lw	a5,28(sp)
80004fce:	0087e793          	ori	a5,a5,8
80004fd2:	ce3e                	sw	a5,28(sp)
        break;
80004fd4:	a01d                	j	80004ffa <.L36>

80004fd6 <.L33>:
    case parity_even:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_EPS_MASK;
80004fd6:	47f2                	lw	a5,28(sp)
80004fd8:	0187e793          	ori	a5,a5,24
80004fdc:	ce3e                	sw	a5,28(sp)
        break;
80004fde:	a831                	j	80004ffa <.L36>

80004fe0 <.L32>:
    case parity_always_1:
        tmp |= UART_LCR_PEN_MASK | UART_LCR_SPS_MASK;
80004fe0:	47f2                	lw	a5,28(sp)
80004fe2:	0287e793          	ori	a5,a5,40
80004fe6:	ce3e                	sw	a5,28(sp)
        break;
80004fe8:	a809                	j	80004ffa <.L36>

80004fea <.L30>:
    case parity_always_0:
        tmp |= UART_LCR_EPS_MASK | UART_LCR_PEN_MASK
80004fea:	47f2                	lw	a5,28(sp)
80004fec:	0387e793          	ori	a5,a5,56
80004ff0:	ce3e                	sw	a5,28(sp)
            | UART_LCR_SPS_MASK;
        break;
80004ff2:	a021                	j	80004ffa <.L36>

80004ff4 <.L29>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
80004ff4:	4789                	li	a5,2
80004ff6:	a8ed                	j	800050f0 <.L44>

80004ff8 <.L45>:
        break;
80004ff8:	0001                	nop

80004ffa <.L36>:
    }

    tmp &= ~(UART_LCR_STB_MASK | UART_LCR_WLS_MASK);
80004ffa:	47f2                	lw	a5,28(sp)
80004ffc:	9be1                	andi	a5,a5,-8
80004ffe:	ce3e                	sw	a5,28(sp)
    switch (config->num_of_stop_bits) {
80005000:	47a2                	lw	a5,8(sp)
80005002:	0087c783          	lbu	a5,8(a5)
80005006:	4709                	li	a4,2
80005008:	00e78e63          	beq	a5,a4,80005024 <.L37>
8000500c:	4709                	li	a4,2
8000500e:	02f74663          	blt	a4,a5,8000503a <.L38>
80005012:	c795                	beqz	a5,8000503e <.L46>
80005014:	4705                	li	a4,1
80005016:	02e79263          	bne	a5,a4,8000503a <.L38>
    case stop_bits_1:
        break;
    case stop_bits_1_5:
        tmp |= UART_LCR_STB_MASK;
8000501a:	47f2                	lw	a5,28(sp)
8000501c:	0047e793          	ori	a5,a5,4
80005020:	ce3e                	sw	a5,28(sp)
        break;
80005022:	a839                	j	80005040 <.L41>

80005024 <.L37>:
    case stop_bits_2:
        if (config->word_length < word_length_6_bits) {
80005024:	47a2                	lw	a5,8(sp)
80005026:	0097c783          	lbu	a5,9(a5)
8000502a:	e399                	bnez	a5,80005030 <.L42>
            /* invalid configuration */
            return status_invalid_argument;
8000502c:	4789                	li	a5,2
8000502e:	a0c9                	j	800050f0 <.L44>

80005030 <.L42>:
        }
        tmp |= UART_LCR_STB_MASK;
80005030:	47f2                	lw	a5,28(sp)
80005032:	0047e793          	ori	a5,a5,4
80005036:	ce3e                	sw	a5,28(sp)
        break;
80005038:	a021                	j	80005040 <.L41>

8000503a <.L38>:
    default:
        /* invalid configuration */
        return status_invalid_argument;
8000503a:	4789                	li	a5,2
8000503c:	a855                	j	800050f0 <.L44>

8000503e <.L46>:
        break;
8000503e:	0001                	nop

80005040 <.L41>:
    }

    ptr->LCR = tmp | UART_LCR_WLS_SET(config->word_length);
80005040:	47a2                	lw	a5,8(sp)
80005042:	0097c783          	lbu	a5,9(a5)
80005046:	0037f713          	andi	a4,a5,3
8000504a:	47f2                	lw	a5,28(sp)
8000504c:	8f5d                	or	a4,a4,a5
8000504e:	47b2                	lw	a5,12(sp)
80005050:	d7d8                	sw	a4,44(a5)

#if defined(HPM_IP_FEATURE_UART_FINE_FIFO_THRLD) && (HPM_IP_FEATURE_UART_FINE_FIFO_THRLD == 1)
    /* reset TX and RX fifo */
    ptr->FCRR = UART_FCRR_TFIFORST_MASK | UART_FCRR_RFIFORST_MASK;
80005052:	47b2                	lw	a5,12(sp)
80005054:	4719                	li	a4,6
80005056:	cf98                	sw	a4,24(a5)
    /* Enable FIFO */
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
        | UART_FCRR_FIFOE_SET(config->fifo_enable)
80005058:	47a2                	lw	a5,8(sp)
8000505a:	00e7c783          	lbu	a5,14(a5)
8000505e:	86be                	mv	a3,a5
        | UART_FCRR_TFIFOT4_SET(config->tx_fifo_level)
80005060:	47a2                	lw	a5,8(sp)
80005062:	00b7c783          	lbu	a5,11(a5)
80005066:	01079713          	slli	a4,a5,0x10
8000506a:	001f07b7          	lui	a5,0x1f0
8000506e:	8ff9                	and	a5,a5,a4
80005070:	00f6e733          	or	a4,a3,a5
        | UART_FCRR_RFIFOT4_SET(config->rx_fifo_level)
80005074:	47a2                	lw	a5,8(sp)
80005076:	00c7c783          	lbu	a5,12(a5) # 1f000c <__AXI_SRAM_segment_size__+0x17000c>
8000507a:	00879693          	slli	a3,a5,0x8
8000507e:	6789                	lui	a5,0x2
80005080:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80005084:	8ff5                	and	a5,a5,a3
80005086:	8f5d                	or	a4,a4,a5
#if defined(HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT) && (HPM_IP_FEATURE_UART_DISABLE_DMA_TIMEOUT == 1)
        | UART_FCRR_TMOUT_RXDMA_DIS_MASK /**< disable RX timeout trigger dma */
#endif
        | UART_FCRR_DMAE_SET(config->dma_enable);
80005088:	47a2                	lw	a5,8(sp)
8000508a:	00d7c783          	lbu	a5,13(a5)
8000508e:	078e                	slli	a5,a5,0x3
80005090:	8ba1                	andi	a5,a5,8
80005092:	8f5d                	or	a4,a4,a5
80005094:	008007b7          	lui	a5,0x800
80005098:	8f5d                	or	a4,a4,a5
    ptr->FCRR = UART_FCRR_FIFOT4EN_MASK
8000509a:	47b2                	lw	a5,12(sp)
8000509c:	cf98                	sw	a4,24(a5)
    ptr->FCR = tmp;
    /* store FCR register value */
    ptr->GPR = tmp;
#endif

    uart_modem_config(ptr, &config->modem_config);
8000509e:	47a2                	lw	a5,8(sp)
800050a0:	07bd                	addi	a5,a5,15 # 80000f <__DLM_segment_end__+0x5c000f>
800050a2:	85be                	mv	a1,a5
800050a4:	4532                	lw	a0,12(sp)
800050a6:	204030ef          	jal	800082aa <uart_modem_config>

#if defined(HPM_IP_FEATURE_UART_RX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_RX_IDLE_DETECT == 1)
    uart_init_rxline_idle_detection(ptr, config->rxidle_config);
800050aa:	47a2                	lw	a5,8(sp)
800050ac:	0127d703          	lhu	a4,18(a5)
800050b0:	0147d783          	lhu	a5,20(a5)
800050b4:	07c2                	slli	a5,a5,0x10
800050b6:	8fd9                	or	a5,a5,a4
800050b8:	873e                	mv	a4,a5
800050ba:	85ba                	mv	a1,a4
800050bc:	4532                	lw	a0,12(sp)
800050be:	594030ef          	jal	80008652 <uart_init_rxline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
    uart_init_txline_idle_detection(ptr, config->txidle_config);
800050c2:	47a2                	lw	a5,8(sp)
800050c4:	0167d703          	lhu	a4,22(a5)
800050c8:	0187d783          	lhu	a5,24(a5)
800050cc:	07c2                	slli	a5,a5,0x10
800050ce:	8fd9                	or	a5,a5,a4
800050d0:	873e                	mv	a4,a5
800050d2:	85ba                	mv	a1,a4
800050d4:	4532                	lw	a0,12(sp)
800050d6:	2885                	jal	80005146 <uart_init_txline_idle_detection>
#endif

#if defined(HPM_IP_FEATURE_UART_RX_EN) && (HPM_IP_FEATURE_UART_RX_EN == 1)
    if (config->rx_enable) {
800050d8:	47a2                	lw	a5,8(sp)
800050da:	01a7c783          	lbu	a5,26(a5)
800050de:	cb81                	beqz	a5,800050ee <.L43>
        ptr->IDLE_CFG |= UART_IDLE_CFG_RXEN_MASK;
800050e0:	47b2                	lw	a5,12(sp)
800050e2:	43d8                	lw	a4,4(a5)
800050e4:	28b01793          	bseti	a5,zero,0xb
800050e8:	8f5d                	or	a4,a4,a5
800050ea:	47b2                	lw	a5,12(sp)
800050ec:	c3d8                	sw	a4,4(a5)

800050ee <.L43>:
    }
#endif
    return status_success;
800050ee:	4781                	li	a5,0

800050f0 <.L44>:
}
800050f0:	853e                	mv	a0,a5
800050f2:	50b2                	lw	ra,44(sp)
800050f4:	6145                	addi	sp,sp,48
800050f6:	8082                	ret

Disassembly of section .text.uart_send_byte:

800050f8 <uart_send_byte>:

    return status_success;
}

hpm_stat_t uart_send_byte(UART_Type *ptr, uint8_t c)
{
800050f8:	1101                	addi	sp,sp,-32
800050fa:	c62a                	sw	a0,12(sp)
800050fc:	87ae                	mv	a5,a1
800050fe:	00f105a3          	sb	a5,11(sp)
    uint32_t retry = 0;
80005102:	ce02                	sw	zero,28(sp)

    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80005104:	a811                	j	80005118 <.L52>

80005106 <.L55>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
80005106:	4772                	lw	a4,28(sp)
80005108:	6785                	lui	a5,0x1
8000510a:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
8000510e:	00e7eb63          	bltu	a5,a4,80005124 <.L58>
            break;
        }
        retry++;
80005112:	47f2                	lw	a5,28(sp)
80005114:	0785                	addi	a5,a5,1
80005116:	ce3e                	sw	a5,28(sp)

80005118 <.L52>:
    while (!(ptr->LSR & UART_LSR_THRE_MASK)) {
80005118:	47b2                	lw	a5,12(sp)
8000511a:	5bdc                	lw	a5,52(a5)
8000511c:	0207f793          	andi	a5,a5,32
80005120:	d3fd                	beqz	a5,80005106 <.L55>
80005122:	a011                	j	80005126 <.L54>

80005124 <.L58>:
            break;
80005124:	0001                	nop

80005126 <.L54>:
    }

    if (retry > HPM_UART_DRV_RETRY_COUNT) {
80005126:	4772                	lw	a4,28(sp)
80005128:	6785                	lui	a5,0x1
8000512a:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
8000512e:	00e7f463          	bgeu	a5,a4,80005136 <.L56>
        return status_timeout;
80005132:	478d                	li	a5,3
80005134:	a031                	j	80005140 <.L57>

80005136 <.L56>:
    }

    ptr->THR = UART_THR_THR_SET(c);
80005136:	00b14703          	lbu	a4,11(sp)
8000513a:	47b2                	lw	a5,12(sp)
8000513c:	d398                	sw	a4,32(a5)
    return status_success;
8000513e:	4781                	li	a5,0

80005140 <.L57>:
}
80005140:	853e                	mv	a0,a5
80005142:	6105                	addi	sp,sp,32
80005144:	8082                	ret

Disassembly of section .text.uart_init_txline_idle_detection:

80005146 <uart_init_txline_idle_detection>:
}
#endif

#if defined(HPM_IP_FEATURE_UART_TX_IDLE_DETECT) && (HPM_IP_FEATURE_UART_TX_IDLE_DETECT == 1)
hpm_stat_t uart_init_txline_idle_detection(UART_Type *ptr, uart_rxline_idle_config_t txidle_config)
{
80005146:	1101                	addi	sp,sp,-32
80005148:	ce06                	sw	ra,28(sp)
8000514a:	c62a                	sw	a0,12(sp)
8000514c:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_TX_IDLE_EN_MASK
8000514e:	47b2                	lw	a5,12(sp)
80005150:	43d8                	lw	a4,4(a5)
80005152:	fc0107b7          	lui	a5,0xfc010
80005156:	17fd                	addi	a5,a5,-1 # fc00ffff <__AHB_SRAM_segment_end__+0xbe07fff>
80005158:	8f7d                	and	a4,a4,a5
8000515a:	47b2                	lw	a5,12(sp)
8000515c:	c3d8                	sw	a4,4(a5)
                    | UART_IDLE_CFG_TX_IDLE_THR_MASK
                    | UART_IDLE_CFG_TX_IDLE_COND_MASK);
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
8000515e:	47b2                	lw	a5,12(sp)
80005160:	43d8                	lw	a4,4(a5)
80005162:	00814783          	lbu	a5,8(sp)
80005166:	01879693          	slli	a3,a5,0x18
8000516a:	010007b7          	lui	a5,0x1000
8000516e:	8efd                	and	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_THR_SET(txidle_config.threshold)
80005170:	00b14783          	lbu	a5,11(sp)
80005174:	01079613          	slli	a2,a5,0x10
80005178:	00ff07b7          	lui	a5,0xff0
8000517c:	8ff1                	and	a5,a5,a2
8000517e:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_TX_IDLE_COND_SET(txidle_config.idle_cond);
80005180:	00a14783          	lbu	a5,10(sp)
80005184:	01979613          	slli	a2,a5,0x19
80005188:	020007b7          	lui	a5,0x2000
8000518c:	8ff1                	and	a5,a5,a2
8000518e:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_TX_IDLE_EN_SET(txidle_config.detect_enable)
80005190:	8f5d                	or	a4,a4,a5
80005192:	47b2                	lw	a5,12(sp)
80005194:	c3d8                	sw	a4,4(a5)

    if (txidle_config.detect_irq_enable) {
80005196:	00914783          	lbu	a5,9(sp)
8000519a:	c799                	beqz	a5,800051a8 <.L97>
        uart_enable_irq(ptr, uart_intr_tx_line_idle);
8000519c:	400005b7          	lui	a1,0x40000
800051a0:	4532                	lw	a0,12(sp)
800051a2:	160030ef          	jal	80008302 <uart_enable_irq>
800051a6:	a031                	j	800051b2 <.L98>

800051a8 <.L97>:
    } else {
        uart_disable_irq(ptr, uart_intr_tx_line_idle);
800051a8:	400005b7          	lui	a1,0x40000
800051ac:	4532                	lw	a0,12(sp)
800051ae:	138030ef          	jal	800082e6 <uart_disable_irq>

800051b2 <.L98>:
    }

    return status_success;
800051b2:	4781                	li	a5,0
}
800051b4:	853e                	mv	a0,a5
800051b6:	40f2                	lw	ra,28(sp)
800051b8:	6105                	addi	sp,sp,32
800051ba:	8082                	ret

Disassembly of section .text.read_pmp_cfg:

800051bc <read_pmp_cfg>:

#define PMP_ENTRY_MAX 16
#define PMA_ENTRY_MAX 16

uint32_t read_pmp_cfg(uint32_t idx)
{
800051bc:	7179                	addi	sp,sp,-48
800051be:	c62a                	sw	a0,12(sp)
    uint32_t pmp_cfg = 0;
800051c0:	d602                	sw	zero,44(sp)
    switch (idx) {
800051c2:	4732                	lw	a4,12(sp)
800051c4:	478d                	li	a5,3
800051c6:	04f70763          	beq	a4,a5,80005214 <.L2>
800051ca:	4732                	lw	a4,12(sp)
800051cc:	478d                	li	a5,3
800051ce:	04e7e963          	bltu	a5,a4,80005220 <.L9>
800051d2:	4732                	lw	a4,12(sp)
800051d4:	4789                	li	a5,2
800051d6:	02f70963          	beq	a4,a5,80005208 <.L4>
800051da:	4732                	lw	a4,12(sp)
800051dc:	4789                	li	a5,2
800051de:	04e7e163          	bltu	a5,a4,80005220 <.L9>
800051e2:	47b2                	lw	a5,12(sp)
800051e4:	c791                	beqz	a5,800051f0 <.L5>
800051e6:	4732                	lw	a4,12(sp)
800051e8:	4785                	li	a5,1
800051ea:	00f70963          	beq	a4,a5,800051fc <.L6>
    case 3:
        pmp_cfg = read_csr(CSR_PMPCFG3);
        break;
    default:
        /* Do nothing */
        break;
800051ee:	a80d                	j	80005220 <.L9>

800051f0 <.L5>:
        pmp_cfg = read_csr(CSR_PMPCFG0);
800051f0:	3a0027f3          	csrr	a5,pmpcfg0
800051f4:	ce3e                	sw	a5,28(sp)
800051f6:	47f2                	lw	a5,28(sp)

800051f8 <.LBE2>:
800051f8:	d63e                	sw	a5,44(sp)
        break;
800051fa:	a025                	j	80005222 <.L7>

800051fc <.L6>:
        pmp_cfg = read_csr(CSR_PMPCFG1);
800051fc:	3a1027f3          	csrr	a5,pmpcfg1
80005200:	d03e                	sw	a5,32(sp)
80005202:	5782                	lw	a5,32(sp)

80005204 <.LBE3>:
80005204:	d63e                	sw	a5,44(sp)
        break;
80005206:	a831                	j	80005222 <.L7>

80005208 <.L4>:
        pmp_cfg = read_csr(CSR_PMPCFG2);
80005208:	3a2027f3          	csrr	a5,pmpcfg2
8000520c:	d23e                	sw	a5,36(sp)
8000520e:	5792                	lw	a5,36(sp)

80005210 <.LBE4>:
80005210:	d63e                	sw	a5,44(sp)
        break;
80005212:	a801                	j	80005222 <.L7>

80005214 <.L2>:
        pmp_cfg = read_csr(CSR_PMPCFG3);
80005214:	3a3027f3          	csrr	a5,pmpcfg3
80005218:	d43e                	sw	a5,40(sp)
8000521a:	57a2                	lw	a5,40(sp)

8000521c <.LBE5>:
8000521c:	d63e                	sw	a5,44(sp)
        break;
8000521e:	a011                	j	80005222 <.L7>

80005220 <.L9>:
        break;
80005220:	0001                	nop

80005222 <.L7>:
    }
    return pmp_cfg;
80005222:	57b2                	lw	a5,44(sp)
}
80005224:	853e                	mv	a0,a5
80005226:	6145                	addi	sp,sp,48
80005228:	8082                	ret

Disassembly of section .text.write_pmp_addr:

8000522a <write_pmp_addr>:
        break;
    }
}

void write_pmp_addr(uint32_t value, uint32_t idx)
{
8000522a:	1141                	addi	sp,sp,-16
8000522c:	c62a                	sw	a0,12(sp)
8000522e:	c42e                	sw	a1,8(sp)
    switch (idx) {
80005230:	4722                	lw	a4,8(sp)
80005232:	47bd                	li	a5,15
80005234:	08e7ec63          	bltu	a5,a4,800052cc <.L38>
80005238:	47a2                	lw	a5,8(sp)
8000523a:	00279713          	slli	a4,a5,0x2
8000523e:	800037b7          	lui	a5,0x80003
80005242:	28478793          	addi	a5,a5,644 # 80003284 <.L21>
80005246:	97ba                	add	a5,a5,a4
80005248:	439c                	lw	a5,0(a5)
8000524a:	8782                	jr	a5

8000524c <.L36>:
    case 0:
        write_csr(CSR_PMPADDR0, value);
8000524c:	47b2                	lw	a5,12(sp)
8000524e:	3b079073          	csrw	pmpaddr0,a5
        break;
80005252:	a8b5                	j	800052ce <.L37>

80005254 <.L35>:
    case 1:
        write_csr(CSR_PMPADDR1, value);
80005254:	47b2                	lw	a5,12(sp)
80005256:	3b179073          	csrw	pmpaddr1,a5
        break;
8000525a:	a895                	j	800052ce <.L37>

8000525c <.L34>:
    case 2:
        write_csr(CSR_PMPADDR2, value);
8000525c:	47b2                	lw	a5,12(sp)
8000525e:	3b279073          	csrw	pmpaddr2,a5
        break;
80005262:	a0b5                	j	800052ce <.L37>

80005264 <.L33>:
    case 3:
        write_csr(CSR_PMPADDR3, value);
80005264:	47b2                	lw	a5,12(sp)
80005266:	3b379073          	csrw	pmpaddr3,a5
        break;
8000526a:	a095                	j	800052ce <.L37>

8000526c <.L32>:
    case 4:
        write_csr(CSR_PMPADDR4, value);
8000526c:	47b2                	lw	a5,12(sp)
8000526e:	3b479073          	csrw	pmpaddr4,a5
        break;
80005272:	a8b1                	j	800052ce <.L37>

80005274 <.L31>:
    case 5:
        write_csr(CSR_PMPADDR5, value);
80005274:	47b2                	lw	a5,12(sp)
80005276:	3b579073          	csrw	pmpaddr5,a5
        break;
8000527a:	a891                	j	800052ce <.L37>

8000527c <.L30>:
    case 6:
        write_csr(CSR_PMPADDR6, value);
8000527c:	47b2                	lw	a5,12(sp)
8000527e:	3b679073          	csrw	pmpaddr6,a5
        break;
80005282:	a0b1                	j	800052ce <.L37>

80005284 <.L29>:
    case 7:
        write_csr(CSR_PMPADDR7, value);
80005284:	47b2                	lw	a5,12(sp)
80005286:	3b779073          	csrw	pmpaddr7,a5
        break;
8000528a:	a091                	j	800052ce <.L37>

8000528c <.L28>:
    case 8:
        write_csr(CSR_PMPADDR8, value);
8000528c:	47b2                	lw	a5,12(sp)
8000528e:	3b879073          	csrw	pmpaddr8,a5
        break;
80005292:	a835                	j	800052ce <.L37>

80005294 <.L27>:
    case 9:
        write_csr(CSR_PMPADDR9, value);
80005294:	47b2                	lw	a5,12(sp)
80005296:	3b979073          	csrw	pmpaddr9,a5
        break;
8000529a:	a815                	j	800052ce <.L37>

8000529c <.L26>:
    case 10:
        write_csr(CSR_PMPADDR10, value);
8000529c:	47b2                	lw	a5,12(sp)
8000529e:	3ba79073          	csrw	pmpaddr10,a5
        break;
800052a2:	a035                	j	800052ce <.L37>

800052a4 <.L25>:
    case 11:
        write_csr(CSR_PMPADDR11, value);
800052a4:	47b2                	lw	a5,12(sp)
800052a6:	3bb79073          	csrw	pmpaddr11,a5
        break;
800052aa:	a015                	j	800052ce <.L37>

800052ac <.L24>:
    case 12:
        write_csr(CSR_PMPADDR12, value);
800052ac:	47b2                	lw	a5,12(sp)
800052ae:	3bc79073          	csrw	pmpaddr12,a5
        break;
800052b2:	a831                	j	800052ce <.L37>

800052b4 <.L23>:
    case 13:
        write_csr(CSR_PMPADDR13, value);
800052b4:	47b2                	lw	a5,12(sp)
800052b6:	3bd79073          	csrw	pmpaddr13,a5
        break;
800052ba:	a811                	j	800052ce <.L37>

800052bc <.L22>:
    case 14:
        write_csr(CSR_PMPADDR14, value);
800052bc:	47b2                	lw	a5,12(sp)
800052be:	3be79073          	csrw	pmpaddr14,a5
        break;
800052c2:	a031                	j	800052ce <.L37>

800052c4 <.L20>:
    case 15:
        write_csr(CSR_PMPADDR15, value);
800052c4:	47b2                	lw	a5,12(sp)
800052c6:	3bf79073          	csrw	pmpaddr15,a5
        break;
800052ca:	a011                	j	800052ce <.L37>

800052cc <.L38>:
    default:
        /* Do nothing */
        break;
800052cc:	0001                	nop

800052ce <.L37>:
    }
}
800052ce:	0001                	nop
800052d0:	0141                	addi	sp,sp,16
800052d2:	8082                	ret

Disassembly of section .text.read_pma_cfg:

800052d4 <read_pma_cfg>:
    return status_success;
}

#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
uint32_t read_pma_cfg(uint32_t idx)
{
800052d4:	7179                	addi	sp,sp,-48
800052d6:	c62a                	sw	a0,12(sp)
    uint32_t pma_cfg = 0;
800052d8:	d602                	sw	zero,44(sp)
    switch (idx) {
800052da:	4732                	lw	a4,12(sp)
800052dc:	478d                	li	a5,3
800052de:	04f70763          	beq	a4,a5,8000532c <.L73>
800052e2:	4732                	lw	a4,12(sp)
800052e4:	478d                	li	a5,3
800052e6:	04e7e963          	bltu	a5,a4,80005338 <.L80>
800052ea:	4732                	lw	a4,12(sp)
800052ec:	4789                	li	a5,2
800052ee:	02f70963          	beq	a4,a5,80005320 <.L75>
800052f2:	4732                	lw	a4,12(sp)
800052f4:	4789                	li	a5,2
800052f6:	04e7e163          	bltu	a5,a4,80005338 <.L80>
800052fa:	47b2                	lw	a5,12(sp)
800052fc:	c791                	beqz	a5,80005308 <.L76>
800052fe:	4732                	lw	a4,12(sp)
80005300:	4785                	li	a5,1
80005302:	00f70963          	beq	a4,a5,80005314 <.L77>
    case 3:
        pma_cfg = read_csr(CSR_PMACFG3);
        break;
    default:
        /* Do nothing */
        break;
80005306:	a80d                	j	80005338 <.L80>

80005308 <.L76>:
        pma_cfg = read_csr(CSR_PMACFG0);
80005308:	bc0027f3          	csrr	a5,0xbc0
8000530c:	ce3e                	sw	a5,28(sp)
8000530e:	47f2                	lw	a5,28(sp)

80005310 <.LBE24>:
80005310:	d63e                	sw	a5,44(sp)
        break;
80005312:	a025                	j	8000533a <.L78>

80005314 <.L77>:
        pma_cfg = read_csr(CSR_PMACFG1);
80005314:	bc1027f3          	csrr	a5,0xbc1
80005318:	d03e                	sw	a5,32(sp)
8000531a:	5782                	lw	a5,32(sp)

8000531c <.LBE25>:
8000531c:	d63e                	sw	a5,44(sp)
        break;
8000531e:	a831                	j	8000533a <.L78>

80005320 <.L75>:
        pma_cfg = read_csr(CSR_PMACFG2);
80005320:	bc2027f3          	csrr	a5,0xbc2
80005324:	d23e                	sw	a5,36(sp)
80005326:	5792                	lw	a5,36(sp)

80005328 <.LBE26>:
80005328:	d63e                	sw	a5,44(sp)
        break;
8000532a:	a801                	j	8000533a <.L78>

8000532c <.L73>:
        pma_cfg = read_csr(CSR_PMACFG3);
8000532c:	bc3027f3          	csrr	a5,0xbc3
80005330:	d43e                	sw	a5,40(sp)
80005332:	57a2                	lw	a5,40(sp)

80005334 <.LBE27>:
80005334:	d63e                	sw	a5,44(sp)
        break;
80005336:	a011                	j	8000533a <.L78>

80005338 <.L80>:
        break;
80005338:	0001                	nop

8000533a <.L78>:
    }
    return pma_cfg;
8000533a:	57b2                	lw	a5,44(sp)
}
8000533c:	853e                	mv	a0,a5
8000533e:	6145                	addi	sp,sp,48
80005340:	8082                	ret

Disassembly of section .text.write_pma_addr:

80005342 <write_pma_addr>:
        /* Do nothing */
        break;
    }
}
void write_pma_addr(uint32_t value, uint32_t idx)
{
80005342:	1141                	addi	sp,sp,-16
80005344:	c62a                	sw	a0,12(sp)
80005346:	c42e                	sw	a1,8(sp)
    switch (idx) {
80005348:	4722                	lw	a4,8(sp)
8000534a:	47bd                	li	a5,15
8000534c:	08e7ec63          	bltu	a5,a4,800053e4 <.L109>
80005350:	47a2                	lw	a5,8(sp)
80005352:	00279713          	slli	a4,a5,0x2
80005356:	800037b7          	lui	a5,0x80003
8000535a:	2c478793          	addi	a5,a5,708 # 800032c4 <.L92>
8000535e:	97ba                	add	a5,a5,a4
80005360:	439c                	lw	a5,0(a5)
80005362:	8782                	jr	a5

80005364 <.L107>:
    case 0:
        write_csr(CSR_PMAADDR0, value);
80005364:	47b2                	lw	a5,12(sp)
80005366:	bd079073          	csrw	0xbd0,a5
        break;
8000536a:	a8b5                	j	800053e6 <.L108>

8000536c <.L106>:
    case 1:
        write_csr(CSR_PMAADDR1, value);
8000536c:	47b2                	lw	a5,12(sp)
8000536e:	bd179073          	csrw	0xbd1,a5
        break;
80005372:	a895                	j	800053e6 <.L108>

80005374 <.L105>:
    case 2:
        write_csr(CSR_PMAADDR2, value);
80005374:	47b2                	lw	a5,12(sp)
80005376:	bd279073          	csrw	0xbd2,a5
        break;
8000537a:	a0b5                	j	800053e6 <.L108>

8000537c <.L104>:
    case 3:
        write_csr(CSR_PMAADDR3, value);
8000537c:	47b2                	lw	a5,12(sp)
8000537e:	bd379073          	csrw	0xbd3,a5
        break;
80005382:	a095                	j	800053e6 <.L108>

80005384 <.L103>:
    case 4:
        write_csr(CSR_PMAADDR4, value);
80005384:	47b2                	lw	a5,12(sp)
80005386:	bd479073          	csrw	0xbd4,a5
        break;
8000538a:	a8b1                	j	800053e6 <.L108>

8000538c <.L102>:
    case 5:
        write_csr(CSR_PMAADDR5, value);
8000538c:	47b2                	lw	a5,12(sp)
8000538e:	bd579073          	csrw	0xbd5,a5
        break;
80005392:	a891                	j	800053e6 <.L108>

80005394 <.L101>:
    case 6:
        write_csr(CSR_PMAADDR6, value);
80005394:	47b2                	lw	a5,12(sp)
80005396:	bd679073          	csrw	0xbd6,a5
        break;
8000539a:	a0b1                	j	800053e6 <.L108>

8000539c <.L100>:
    case 7:
        write_csr(CSR_PMAADDR7, value);
8000539c:	47b2                	lw	a5,12(sp)
8000539e:	bd779073          	csrw	0xbd7,a5
        break;
800053a2:	a091                	j	800053e6 <.L108>

800053a4 <.L99>:
    case 8:
        write_csr(CSR_PMAADDR8, value);
800053a4:	47b2                	lw	a5,12(sp)
800053a6:	bd879073          	csrw	0xbd8,a5
        break;
800053aa:	a835                	j	800053e6 <.L108>

800053ac <.L98>:
    case 9:
        write_csr(CSR_PMAADDR9, value);
800053ac:	47b2                	lw	a5,12(sp)
800053ae:	bd979073          	csrw	0xbd9,a5
        break;
800053b2:	a815                	j	800053e6 <.L108>

800053b4 <.L97>:
    case 10:
        write_csr(CSR_PMAADDR10, value);
800053b4:	47b2                	lw	a5,12(sp)
800053b6:	bda79073          	csrw	0xbda,a5
        break;
800053ba:	a035                	j	800053e6 <.L108>

800053bc <.L96>:
    case 11:
        write_csr(CSR_PMAADDR11, value);
800053bc:	47b2                	lw	a5,12(sp)
800053be:	bdb79073          	csrw	0xbdb,a5
        break;
800053c2:	a015                	j	800053e6 <.L108>

800053c4 <.L95>:
    case 12:
        write_csr(CSR_PMAADDR12, value);
800053c4:	47b2                	lw	a5,12(sp)
800053c6:	bdc79073          	csrw	0xbdc,a5
        break;
800053ca:	a831                	j	800053e6 <.L108>

800053cc <.L94>:
    case 13:
        write_csr(CSR_PMAADDR13, value);
800053cc:	47b2                	lw	a5,12(sp)
800053ce:	bdd79073          	csrw	0xbdd,a5
        break;
800053d2:	a811                	j	800053e6 <.L108>

800053d4 <.L93>:
    case 14:
        write_csr(CSR_PMAADDR14, value);
800053d4:	47b2                	lw	a5,12(sp)
800053d6:	bde79073          	csrw	0xbde,a5
        break;
800053da:	a031                	j	800053e6 <.L108>

800053dc <.L91>:
    case 15:
        write_csr(CSR_PMAADDR15, value);
800053dc:	47b2                	lw	a5,12(sp)
800053de:	bdf79073          	csrw	0xbdf,a5
        break;
800053e2:	a011                	j	800053e6 <.L108>

800053e4 <.L109>:
    default:
        /* Do nothing */
        break;
800053e4:	0001                	nop

800053e6 <.L108>:
    }
}
800053e6:	0001                	nop
800053e8:	0141                	addi	sp,sp,16
800053ea:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_unlock:

800053ec <pwmv2_shadow_register_unlock>:
{
800053ec:	1141                	addi	sp,sp,-16
800053ee:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL0 = PWM_UNLOCK_KEY;
800053f0:	47b2                	lw	a5,12(sp)
800053f2:	b0382737          	lui	a4,0xb0382
800053f6:	60770713          	addi	a4,a4,1543 # b0382607 <__FLASH_segment_end__+0x2f382607>
800053fa:	c398                	sw	a4,0(a5)
}
800053fc:	0001                	nop
800053fe:	0141                	addi	sp,sp,16
80005400:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_trigmux:

80005402 <pwmv2_select_cmp_trigmux>:
{
80005402:	1141                	addi	sp,sp,-16
80005404:	c62a                	sw	a0,12(sp)
80005406:	87ae                	mv	a5,a1
80005408:	8732                	mv	a4,a2
8000540a:	00f105a3          	sb	a5,11(sp)
8000540e:	87ba                	mv	a5,a4
80005410:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_TRIG_SEL_MASK) | PWMV2_CMP_CFG_CMP_TRIG_SEL_SET(trig_index);
80005414:	00b14783          	lbu	a5,11(sp)
80005418:	4732                	lw	a4,12(sp)
8000541a:	08078793          	addi	a5,a5,128
8000541e:	0792                	slli	a5,a5,0x4
80005420:	97ba                	add	a5,a5,a4
80005422:	4398                	lw	a4,0(a5)
80005424:	900007b7          	lui	a5,0x90000
80005428:	17fd                	addi	a5,a5,-1 # 8fffffff <__FLASH_segment_end__+0xeffffff>
8000542a:	00f776b3          	and	a3,a4,a5
8000542e:	00a14783          	lbu	a5,10(sp)
80005432:	01c79713          	slli	a4,a5,0x1c
80005436:	700007b7          	lui	a5,0x70000
8000543a:	8f7d                	and	a4,a4,a5
8000543c:	00b14783          	lbu	a5,11(sp)
80005440:	8f55                	or	a4,a4,a3
80005442:	46b2                	lw	a3,12(sp)
80005444:	08078793          	addi	a5,a5,128 # 70000080 <_extram_size+0x6e000080>
80005448:	0792                	slli	a5,a5,0x4
8000544a:	97b6                	add	a5,a5,a3
8000544c:	c398                	sw	a4,0(a5)
}
8000544e:	0001                	nop
80005450:	0141                	addi	sp,sp,16
80005452:	8082                	ret

Disassembly of section .text.pwmv2_cmp_update_trig_time:

80005454 <pwmv2_cmp_update_trig_time>:
{
80005454:	1141                	addi	sp,sp,-16
80005456:	c62a                	sw	a0,12(sp)
80005458:	87ae                	mv	a5,a1
8000545a:	8732                	mv	a4,a2
8000545c:	00f105a3          	sb	a5,11(sp)
80005460:	87ba                	mv	a5,a4
80005462:	00f10523          	sb	a5,10(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_UPDATE_TIME_MASK) | PWMV2_CMP_CFG_CMP_UPDATE_TIME_SET(trig_time);
80005466:	00b14783          	lbu	a5,11(sp)
8000546a:	4732                	lw	a4,12(sp)
8000546c:	08078793          	addi	a5,a5,128
80005470:	0792                	slli	a5,a5,0x4
80005472:	97ba                	add	a5,a5,a4
80005474:	4398                	lw	a4,0(a5)
80005476:	f90007b7          	lui	a5,0xf9000
8000547a:	17fd                	addi	a5,a5,-1 # f8ffffff <__AHB_SRAM_segment_end__+0x8df7fff>
8000547c:	00f776b3          	and	a3,a4,a5
80005480:	00a14783          	lbu	a5,10(sp)
80005484:	01879713          	slli	a4,a5,0x18
80005488:	070007b7          	lui	a5,0x7000
8000548c:	8f7d                	and	a4,a4,a5
8000548e:	00b14783          	lbu	a5,11(sp)
80005492:	8f55                	or	a4,a4,a3
80005494:	46b2                	lw	a3,12(sp)
80005496:	08078793          	addi	a5,a5,128 # 7000080 <_extram_size+0x5000080>
8000549a:	0792                	slli	a5,a5,0x4
8000549c:	97b6                	add	a5,a5,a3
8000549e:	c398                	sw	a4,0(a5)
}
800054a0:	0001                	nop
800054a2:	0141                	addi	sp,sp,16
800054a4:	8082                	ret

Disassembly of section .text.pwmv2_select_cmp_source:

800054a6 <pwmv2_select_cmp_source>:
{
800054a6:	1141                	addi	sp,sp,-16
800054a8:	c62a                	sw	a0,12(sp)
800054aa:	87ae                	mv	a5,a1
800054ac:	8736                	mv	a4,a3
800054ae:	00f105a3          	sb	a5,11(sp)
800054b2:	87b2                	mv	a5,a2
800054b4:	00f10523          	sb	a5,10(sp)
800054b8:	87ba                	mv	a5,a4
800054ba:	00f104a3          	sb	a5,9(sp)
    pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_IN_SEL_MASK) | PWMV2_CMP_CFG_CMP_IN_SEL_SET((cmp_sel + index));
800054be:	00b14783          	lbu	a5,11(sp)
800054c2:	4732                	lw	a4,12(sp)
800054c4:	08078793          	addi	a5,a5,128
800054c8:	0792                	slli	a5,a5,0x4
800054ca:	97ba                	add	a5,a5,a4
800054cc:	4398                	lw	a4,0(a5)
800054ce:	ffc107b7          	lui	a5,0xffc10
800054d2:	17fd                	addi	a5,a5,-1 # ffc0ffff <__AHB_SRAM_segment_end__+0xfa07fff>
800054d4:	00f776b3          	and	a3,a4,a5
800054d8:	00a14703          	lbu	a4,10(sp)
800054dc:	00914783          	lbu	a5,9(sp)
800054e0:	97ba                	add	a5,a5,a4
800054e2:	01079713          	slli	a4,a5,0x10
800054e6:	003f07b7          	lui	a5,0x3f0
800054ea:	8f7d                	and	a4,a4,a5
800054ec:	00b14783          	lbu	a5,11(sp)
800054f0:	8f55                	or	a4,a4,a3
800054f2:	46b2                	lw	a3,12(sp)
800054f4:	08078793          	addi	a5,a5,128 # 3f0080 <__DLM_segment_end__+0x1b0080>
800054f8:	0792                	slli	a5,a5,0x4
800054fa:	97b6                	add	a5,a5,a3
800054fc:	c398                	sw	a4,0(a5)
}
800054fe:	0001                	nop
80005500:	0141                	addi	sp,sp,16
80005502:	8082                	ret

Disassembly of section .text.pwmv2_cmp_select_counter:

80005504 <pwmv2_cmp_select_counter>:
{
80005504:	1141                	addi	sp,sp,-16
80005506:	c62a                	sw	a0,12(sp)
80005508:	87ae                	mv	a5,a1
8000550a:	8732                	mv	a4,a2
8000550c:	00f105a3          	sb	a5,11(sp)
80005510:	87ba                	mv	a5,a4
80005512:	00f10523          	sb	a5,10(sp)
    if (cmp_index >= 16) {
80005516:	00b14703          	lbu	a4,11(sp)
8000551a:	47bd                	li	a5,15
8000551c:	02e7fc63          	bgeu	a5,a4,80005554 <.L10>
        pwm_x->CMP[cmp_index].CFG = (pwm_x->CMP[cmp_index].CFG & ~PWMV2_CMP_CFG_CMP_CNT_MASK) | PWMV2_CMP_CFG_CMP_CNT_SET((counter_index));
80005520:	00b14783          	lbu	a5,11(sp)
80005524:	4732                	lw	a4,12(sp)
80005526:	08078793          	addi	a5,a5,128
8000552a:	0792                	slli	a5,a5,0x4
8000552c:	97ba                	add	a5,a5,a4
8000552e:	4398                	lw	a4,0(a5)
80005530:	77d1                	lui	a5,0xffff4
80005532:	17fd                	addi	a5,a5,-1 # ffff3fff <__AHB_SRAM_segment_end__+0xfdebfff>
80005534:	00f776b3          	and	a3,a4,a5
80005538:	00a14783          	lbu	a5,10(sp)
8000553c:	07ba                	slli	a5,a5,0xe
8000553e:	0807c733          	zext.h	a4,a5
80005542:	00b14783          	lbu	a5,11(sp)
80005546:	8f55                	or	a4,a4,a3
80005548:	46b2                	lw	a3,12(sp)
8000554a:	08078793          	addi	a5,a5,128
8000554e:	0792                	slli	a5,a5,0x4
80005550:	97b6                	add	a5,a5,a3
80005552:	c398                	sw	a4,0(a5)

80005554 <.L10>:
}
80005554:	0001                	nop
80005556:	0141                	addi	sp,sp,16
80005558:	8082                	ret

Disassembly of section .text.pwmv2_config_async_fault_source:

8000555a <pwmv2_config_async_fault_source>:
        pwmv2_shadow_register_lock(pwm_x);
    }
}

void pwmv2_config_async_fault_source(PWMV2_Type *pwm_x, pwm_channel_t index, pwmv2_async_fault_source_config_t *config)
{
8000555a:	1141                	addi	sp,sp,-16
8000555c:	c62a                	sw	a0,12(sp)
8000555e:	87ae                	mv	a5,a1
80005560:	c232                	sw	a2,4(sp)
80005562:	00f105a3          	sb	a5,11(sp)
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
80005566:	00b14783          	lbu	a5,11(sp)
8000556a:	4732                	lw	a4,12(sp)
8000556c:	07c1                	addi	a5,a5,16
8000556e:	0792                	slli	a5,a5,0x4
80005570:	97ba                	add	a5,a5,a4
80005572:	4398                	lw	a4,0(a5)
80005574:	77fd                	lui	a5,0xfffff
80005576:	0bf78793          	addi	a5,a5,191 # fffff0bf <__AHB_SRAM_segment_end__+0xfdf70bf>
8000557a:	8f7d                	and	a4,a4,a5
        | PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_SET(config->async_signal_from_pad_index)
8000557c:	4792                	lw	a5,4(sp)
8000557e:	0007c783          	lbu	a5,0(a5)
80005582:	00879693          	slli	a3,a5,0x8
80005586:	6785                	lui	a5,0x1
80005588:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
8000558c:	8ff5                	and	a5,a5,a3
8000558e:	00f766b3          	or	a3,a4,a5
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
80005592:	4792                	lw	a5,4(sp)
80005594:	0017c783          	lbu	a5,1(a5)
80005598:	079a                	slli	a5,a5,0x6
8000559a:	0407f713          	andi	a4,a5,64
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
8000559e:	00b14783          	lbu	a5,11(sp)
        | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_SET(config->fault_async_pad_level);
800055a2:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = (pwm_x->PWM[index].CFG0 & ~(PWMV2_PWM_CFG0_FAULT_SEL_ASYNC_MASK | PWMV2_PWM_CFG0_FAULT_POL_ASYNC_MASK))
800055a4:	46b2                	lw	a3,12(sp)
800055a6:	07c1                	addi	a5,a5,16
800055a8:	0792                	slli	a5,a5,0x4
800055aa:	97b6                	add	a5,a5,a3
800055ac:	c398                	sw	a4,0(a5)
}
800055ae:	0001                	nop
800055b0:	0141                	addi	sp,sp,16
800055b2:	8082                	ret

Disassembly of section .text.pwmv2_config_pwm:

800055b4 <pwmv2_config_pwm>:

void pwmv2_config_pwm(PWMV2_Type *pwm_x, pwm_channel_t index,
                                  pwmv2_config_t *config, bool enable_pair_mode)
{
800055b4:	1101                	addi	sp,sp,-32
800055b6:	ce06                	sw	ra,28(sp)
800055b8:	c62a                	sw	a0,12(sp)
800055ba:	87ae                	mv	a5,a1
800055bc:	c232                	sw	a2,4(sp)
800055be:	8736                	mv	a4,a3
800055c0:	00f105a3          	sb	a5,11(sp)
800055c4:	87ba                	mv	a5,a4
800055c6:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800055ca:	4792                	lw	a5,4(sp)
800055cc:	0047c783          	lbu	a5,4(a5)
800055d0:	01879713          	slli	a4,a5,0x18
800055d4:	010007b7          	lui	a5,0x1000
800055d8:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800055da:	4792                	lw	a5,4(sp)
800055dc:	0037c783          	lbu	a5,3(a5) # 1000003 <_flash_size+0x3>
800055e0:	0786                	slli	a5,a5,0x1
800055e2:	8b89                	andi	a5,a5,2
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
800055e4:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
800055e6:	4792                	lw	a5,4(sp)
800055e8:	0017c783          	lbu	a5,1(a5)
800055ec:	0796                	slli	a5,a5,0x5
800055ee:	0207f793          	andi	a5,a5,32
                            PWMV2_PWM_CFG0_OUT_POLARITY_SET(config->invert_output) |
800055f2:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
800055f4:	4792                	lw	a5,4(sp)
800055f6:	0027c783          	lbu	a5,2(a5)
800055fa:	0792                	slli	a5,a5,0x4
800055fc:	8bc1                	andi	a5,a5,16
                            PWMV2_PWM_CFG0_FAULT_EN_ASYNC_SET(config->enable_async_fault) |
800055fe:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80005600:	4792                	lw	a5,4(sp)
80005602:	0087c783          	lbu	a5,8(a5)
80005606:	078a                	slli	a5,a5,0x2
80005608:	8b91                	andi	a5,a5,4
                            PWMV2_PWM_CFG0_FAULT_EN_SYNC_SET(config->enable_sync_fault) |
8000560a:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG0_POLARITY_OPT0_SET(config->enable_polarity_shadow);
8000560c:	4792                	lw	a5,4(sp)
8000560e:	0057c783          	lbu	a5,5(a5)
80005612:	86be                	mv	a3,a5
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
80005614:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG0_POL_UPDATE_SEL_SET(config->update_polarity_time) |
80005618:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG0 = PWMV2_PWM_CFG0_TRIG_SEL4_SET(config->enable_four_cmp) |
8000561a:	46b2                	lw	a3,12(sp)
8000561c:	07c1                	addi	a5,a5,16
8000561e:	0792                	slli	a5,a5,0x4
80005620:	97b6                	add	a5,a5,a3
80005622:	c398                	sw	a4,0(a5)
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005624:	4792                	lw	a5,4(sp)
80005626:	0007c783          	lbu	a5,0(a5)
8000562a:	01c79713          	slli	a4,a5,0x1c
8000562e:	100007b7          	lui	a5,0x10000
80005632:	8f7d                	and	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005634:	4792                	lw	a5,4(sp)
80005636:	00f7c783          	lbu	a5,15(a5) # 1000000f <_extram_size+0xe00000f>
8000563a:	01a79693          	slli	a3,a5,0x1a
8000563e:	0c0007b7          	lui	a5,0xc000
80005642:	8ff5                	and	a5,a5,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
80005644:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005646:	4792                	lw	a5,4(sp)
80005648:	00b7c783          	lbu	a5,11(a5) # c00000b <_extram_size+0xa00000b>
8000564c:	01879693          	slli	a3,a5,0x18
80005650:	030007b7          	lui	a5,0x3000
80005654:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_UPDATE_TIME_SET(config->force_shadow_trigger) |
80005656:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005658:	4792                	lw	a5,4(sp)
8000565a:	00c7c783          	lbu	a5,12(a5) # 300000c <_extram_size+0x100000c>
8000565e:	01679693          	slli	a3,a5,0x16
80005662:	00c007b7          	lui	a5,0xc00
80005666:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_MODE_SET(config->fault_mode) |
80005668:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
8000566a:	00a14783          	lbu	a5,10(sp)
8000566e:	01479693          	slli	a3,a5,0x14
80005672:	001007b7          	lui	a5,0x100
80005676:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FAULT_REC_TIME_SET(config->fault_recovery_trigger) |
80005678:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
8000567a:	4792                	lw	a5,4(sp)
8000567c:	0097c783          	lbu	a5,9(a5) # 100009 <__AXI_SRAM_segment_size__+0x80009>
80005680:	01279693          	slli	a3,a5,0x12
80005684:	000c07b7          	lui	a5,0xc0
80005688:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PAIR_MODE_SET(enable_pair_mode) |
8000568a:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
8000568c:	4792                	lw	a5,4(sp)
8000568e:	0117c783          	lbu	a5,17(a5) # c0011 <__AXI_SRAM_segment_size__+0x40011>
80005692:	01079693          	slli	a3,a5,0x10
80005696:	000307b7          	lui	a5,0x30
8000569a:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_PWM_LOGIC_SET(config->logic) |
8000569c:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
8000569e:	4792                	lw	a5,4(sp)
800056a0:	00e7c783          	lbu	a5,14(a5) # 3000e <__FLASH_segment_used_size__+0x27fc6>
800056a4:	00c79693          	slli	a3,a5,0xc
800056a8:	679d                	lui	a5,0x7
800056aa:	8ff5                	and	a5,a5,a3
                            PWMV2_PWM_CFG1_FORCE_TIME_SET(config->force_trigger) |
800056ac:	8f5d                	or	a4,a4,a5
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800056ae:	4792                	lw	a5,4(sp)
800056b0:	0107c783          	lbu	a5,16(a5) # 7010 <__HEAPSIZE__+0x3010>
800056b4:	07a2                	slli	a5,a5,0x8
800056b6:	7007f793          	andi	a5,a5,1792
                            PWMV2_PWM_CFG1_FORCE_TRIG_SEL_SET(config->force_shadow_trigmux_index) |
800056ba:	00f766b3          	or	a3,a4,a5
                            PWMV2_PWM_CFG1_FAULT_REC_SEL_SET(config->fault_recovery_trigmux_index);
800056be:	4792                	lw	a5,4(sp)
800056c0:	00d7c783          	lbu	a5,13(a5)
800056c4:	0077f713          	andi	a4,a5,7
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800056c8:	00b14783          	lbu	a5,11(sp)
                            PWMV2_PWM_CFG1_FORCE_ACT_SEL_SET(config->force_trigmux_index) |
800056cc:	8f55                	or	a4,a4,a3
    pwm_x->PWM[index].CFG1 = PWMV2_PWM_CFG1_HIGHZ_EN_N_SET(config->enable_output) |
800056ce:	46b2                	lw	a3,12(sp)
800056d0:	07c1                	addi	a5,a5,16
800056d2:	0792                	slli	a5,a5,0x4
800056d4:	97b6                	add	a5,a5,a3
800056d6:	c3d8                	sw	a4,4(a5)
    pwmv2_config_async_fault_source(pwm_x, index, &config->async_fault_source);
800056d8:	4792                	lw	a5,4(sp)
800056da:	00678713          	addi	a4,a5,6
800056de:	00b14783          	lbu	a5,11(sp)
800056e2:	863a                	mv	a2,a4
800056e4:	85be                	mv	a1,a5
800056e6:	4532                	lw	a0,12(sp)
800056e8:	3d8d                	jal	8000555a <pwmv2_config_async_fault_source>
    if (enable_pair_mode) {
800056ea:	00a14783          	lbu	a5,10(sp)
800056ee:	cf99                	beqz	a5,8000570c <.L28>
        pwmv2_set_dead_area_hrpwm(pwm_x, index, (uint16_t)config->dead_zone_in_half_cycle, config->dead_zone_hrpwm);
800056f0:	4792                	lw	a5,4(sp)
800056f2:	4bdc                	lw	a5,20(a5)
800056f4:	0807c733          	zext.h	a4,a5
800056f8:	4792                	lw	a5,4(sp)
800056fa:	0187c683          	lbu	a3,24(a5)
800056fe:	00b14783          	lbu	a5,11(sp)
80005702:	863a                	mv	a2,a4
80005704:	85be                	mv	a1,a5
80005706:	4532                	lw	a0,12(sp)
80005708:	1b6030ef          	jal	800088be <pwmv2_set_dead_area_hrpwm>

8000570c <.L28>:
    }
}
8000570c:	0001                	nop
8000570e:	40f2                	lw	ra,28(sp)
80005710:	6105                	addi	sp,sp,32
80005712:	8082                	ret

Disassembly of section .text.adc16_get_default_config:

80005714 <adc16_get_default_config>:
#ifndef ADC16_RETRY_TO_GET_RESULT_COUNT
#define ADC16_RETRY_TO_GET_RESULT_COUNT (100U)
#endif

void adc16_get_default_config(adc16_config_t *config)
{
80005714:	1141                	addi	sp,sp,-16
80005716:	c62a                	sw	a0,12(sp)
    config->res                = adc16_res_16_bits;
80005718:	47b2                	lw	a5,12(sp)
8000571a:	4755                	li	a4,21
8000571c:	00e78023          	sb	a4,0(a5)
    config->conv_mode          = adc16_conv_mode_oneshot;
80005720:	47b2                	lw	a5,12(sp)
80005722:	000780a3          	sb	zero,1(a5)
    config->adc_clk_div        = adc16_clock_divider_1;
80005726:	47b2                	lw	a5,12(sp)
80005728:	4705                	li	a4,1
8000572a:	c3d8                	sw	a4,4(a5)
    config->wait_dis           = true;
8000572c:	47b2                	lw	a5,12(sp)
8000572e:	4705                	li	a4,1
80005730:	00e784a3          	sb	a4,9(a5)
    config->sel_sync_ahb       = true;
80005734:	47b2                	lw	a5,12(sp)
80005736:	4705                	li	a4,1
80005738:	00e78523          	sb	a4,10(a5)
    config->port3_realtime     = false;
8000573c:	47b2                	lw	a5,12(sp)
8000573e:	00078423          	sb	zero,8(a5)
    config->adc_ahb_en         = false;
80005742:	47b2                	lw	a5,12(sp)
80005744:	000785a3          	sb	zero,11(a5)
}
80005748:	0001                	nop
8000574a:	0141                	addi	sp,sp,16
8000574c:	8082                	ret

Disassembly of section .text.pcfg_dcdc_switch_to_dcm_mode:

8000574e <pcfg_dcdc_switch_to_dcm_mode>:
    ptr->DCDC_LPMODE = (ptr->DCDC_LPMODE & ~PCFG_DCDC_LPMODE_STBY_VOLT_MASK) | PCFG_DCDC_LPMODE_STBY_VOLT_SET(mv);
    return stat;
}

void pcfg_dcdc_switch_to_dcm_mode(PCFG_Type *ptr)
{
8000574e:	7139                	addi	sp,sp,-64
80005750:	c62a                	sw	a0,12(sp)
    const uint8_t pcfc_dcdc_min_duty_cycle[] = {
80005752:	800037b7          	lui	a5,0x80003
80005756:	30478793          	addi	a5,a5,772 # 80003304 <.LC0>
8000575a:	0007a883          	lw	a7,0(a5)
8000575e:	0047a803          	lw	a6,4(a5)
80005762:	4788                	lw	a0,8(a5)
80005764:	47cc                	lw	a1,12(a5)
80005766:	4b90                	lw	a2,16(a5)
80005768:	4bd4                	lw	a3,20(a5)
8000576a:	4f98                	lw	a4,24(a5)
8000576c:	4fdc                	lw	a5,28(a5)
8000576e:	ce46                	sw	a7,28(sp)
80005770:	d042                	sw	a6,32(sp)
80005772:	d22a                	sw	a0,36(sp)
80005774:	d42e                	sw	a1,40(sp)
80005776:	d632                	sw	a2,44(sp)
80005778:	d836                	sw	a3,48(sp)
8000577a:	da3a                	sw	a4,52(sp)
8000577c:	dc3e                	sw	a5,56(sp)
        0x76, 0x78, 0x78, 0x78, 0x78, 0x7A, 0x7A, 0x7A,
        0x7A, 0x7C, 0x7C, 0x7C, 0x7E, 0x7E, 0x7E, 0x7E
    };
    uint16_t voltage;

    ptr->DCDC_MODE |= 0x77000u;
8000577e:	47b2                	lw	a5,12(sp)
80005780:	4b98                	lw	a4,16(a5)
80005782:	000777b7          	lui	a5,0x77
80005786:	8f5d                	or	a4,a4,a5
80005788:	47b2                	lw	a5,12(sp)
8000578a:	cb98                	sw	a4,16(a5)
    ptr->DCDC_ADVMODE = (ptr->DCDC_ADVMODE & ~0x73F0067u) | 0x4120067u;
8000578c:	47b2                	lw	a5,12(sp)
8000578e:	5398                	lw	a4,32(a5)
80005790:	f8c107b7          	lui	a5,0xf8c10
80005794:	f9878793          	addi	a5,a5,-104 # f8c0ff98 <__AHB_SRAM_segment_end__+0x8a07f98>
80005798:	8f7d                	and	a4,a4,a5
8000579a:	041207b7          	lui	a5,0x4120
8000579e:	06778793          	addi	a5,a5,103 # 4120067 <_extram_size+0x2120067>
800057a2:	8f5d                	or	a4,a4,a5
800057a4:	47b2                	lw	a5,12(sp)
800057a6:	d398                	sw	a4,32(a5)
    ptr->DCDC_PROT &= ~PCFG_DCDC_PROT_SHORT_CURRENT_MASK;
800057a8:	47b2                	lw	a5,12(sp)
800057aa:	4f9c                	lw	a5,24(a5)
800057ac:	fef7f713          	andi	a4,a5,-17
800057b0:	47b2                	lw	a5,12(sp)
800057b2:	cf98                	sw	a4,24(a5)
    ptr->DCDC_PROT |= PCFG_DCDC_PROT_DISABLE_SHORT_MASK;
800057b4:	47b2                	lw	a5,12(sp)
800057b6:	4f9c                	lw	a5,24(a5)
800057b8:	0807e713          	ori	a4,a5,128
800057bc:	47b2                	lw	a5,12(sp)
800057be:	cf98                	sw	a4,24(a5)
    ptr->DCDC_MISC = 0x100000u;
800057c0:	47b2                	lw	a5,12(sp)
800057c2:	00100737          	lui	a4,0x100
800057c6:	d798                	sw	a4,40(a5)
    voltage = PCFG_DCDC_MODE_VOLT_GET(ptr->DCDC_MODE);
800057c8:	47b2                	lw	a5,12(sp)
800057ca:	4b9c                	lw	a5,16(a5)
800057cc:	0807c733          	zext.h	a4,a5
800057d0:	6785                	lui	a5,0x1
800057d2:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
800057d4:	8ff9                	and	a5,a5,a4
800057d6:	02f11f23          	sh	a5,62(sp)
    voltage = (voltage - 600) / 25;
800057da:	03e15783          	lhu	a5,62(sp)
800057de:	da878793          	addi	a5,a5,-600
800057e2:	51eb8737          	lui	a4,0x51eb8
800057e6:	51f70713          	addi	a4,a4,1311 # 51eb851f <_extram_size+0x4feb851f>
800057ea:	02e79733          	mulh	a4,a5,a4
800057ee:	870d                	srai	a4,a4,0x3
800057f0:	87fd                	srai	a5,a5,0x1f
800057f2:	40f707b3          	sub	a5,a4,a5
800057f6:	02f11f23          	sh	a5,62(sp)
    ptr->DCDC_ADVPARAM = (ptr->DCDC_ADVPARAM & ~PCFG_DCDC_ADVPARAM_MIN_DUT_MASK) | PCFG_DCDC_ADVPARAM_MIN_DUT_SET(pcfc_dcdc_min_duty_cycle[voltage]);
800057fa:	47b2                	lw	a5,12(sp)
800057fc:	53d8                	lw	a4,36(a5)
800057fe:	77e1                	lui	a5,0xffff8
80005800:	0ff78793          	addi	a5,a5,255 # ffff80ff <__AHB_SRAM_segment_end__+0xfdf00ff>
80005804:	8f7d                	and	a4,a4,a5
80005806:	03e15783          	lhu	a5,62(sp)
8000580a:	04078793          	addi	a5,a5,64
8000580e:	978a                	add	a5,a5,sp
80005810:	fdc7c783          	lbu	a5,-36(a5)
80005814:	00879693          	slli	a3,a5,0x8
80005818:	67a1                	lui	a5,0x8
8000581a:	f0078793          	addi	a5,a5,-256 # 7f00 <__HEAPSIZE__+0x3f00>
8000581e:	8ff5                	and	a5,a5,a3
80005820:	8f5d                	or	a4,a4,a5
80005822:	47b2                	lw	a5,12(sp)
80005824:	d3d8                	sw	a4,36(a5)
}
80005826:	0001                	nop
80005828:	6121                	addi	sp,sp,64
8000582a:	8082                	ret

Disassembly of section .text.qeiv2_config_phmax_phparam:

8000582c <qeiv2_config_phmax_phparam>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] phmax maximum phcnt number, phcnt will rollover to 0 when it upcount to (phmax-1)
 */
static inline void qeiv2_config_phmax_phparam(QEIV2_Type *qeiv2_x, uint32_t phmax)
{
8000582c:	1101                	addi	sp,sp,-32
8000582e:	c62a                	sw	a0,12(sp)
80005830:	c42e                	sw	a1,8(sp)
    uint32_t tmp;

    if (phmax > 0u) {
80005832:	47a2                	lw	a5,8(sp)
80005834:	c781                	beqz	a5,8000583c <.L3>
        phmax--;
80005836:	47a2                	lw	a5,8(sp)
80005838:	17fd                	addi	a5,a5,-1
8000583a:	c43e                	sw	a5,8(sp)

8000583c <.L3>:
    }
    qeiv2_x->PHCFG = QEIV2_PHCFG_PHMAX_SET(phmax);
8000583c:	47b2                	lw	a5,12(sp)
8000583e:	4722                	lw	a4,8(sp)
80005840:	c3d8                	sw	a4,4(a5)
    if (phmax == 0u) {
80005842:	47a2                	lw	a5,8(sp)
80005844:	e791                	bnez	a5,80005850 <.L4>
        qeiv2_x->PHASE_PARAM = 0xFFFFFFFFu;
80005846:	47b2                	lw	a5,12(sp)
80005848:	577d                	li	a4,-1
8000584a:	22e7a823          	sw	a4,560(a5)
    } else {
        tmp = (0x80000000u / (phmax + 1u));
        tmp <<= 1u;
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
    }
}
8000584e:	a839                	j	8000586c <.L6>

80005850 <.L4>:
        tmp = (0x80000000u / (phmax + 1u));
80005850:	47a2                	lw	a5,8(sp)
80005852:	0785                	addi	a5,a5,1
80005854:	80000737          	lui	a4,0x80000
80005858:	02f757b3          	divu	a5,a4,a5
8000585c:	ce3e                	sw	a5,28(sp)
        tmp <<= 1u;
8000585e:	47f2                	lw	a5,28(sp)
80005860:	0786                	slli	a5,a5,0x1
80005862:	ce3e                	sw	a5,28(sp)
        qeiv2_x->PHASE_PARAM = QEIV2_PHASE_PARAM_PHASE_PARAM_SET(tmp);
80005864:	47b2                	lw	a5,12(sp)
80005866:	4772                	lw	a4,28(sp)
80005868:	22e7a823          	sw	a4,560(a5)

8000586c <.L6>:
}
8000586c:	0001                	nop
8000586e:	6105                	addi	sp,sp,32
80005870:	8082                	ret

Disassembly of section .text.qeiv2_reset_counter:

80005872 <qeiv2_reset_counter>:
 * @brief reset zcnt, spdcnt and tmrcnt to 0, reset phcnt to phidx.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_reset_counter(QEIV2_Type *qeiv2_x)
{
80005872:	1141                	addi	sp,sp,-16
80005874:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR |= QEIV2_CR_RSTCNT_MASK;
80005876:	47b2                	lw	a5,12(sp)
80005878:	439c                	lw	a5,0(a5)
8000587a:	0107e713          	ori	a4,a5,16
8000587e:	47b2                	lw	a5,12(sp)
80005880:	c398                	sw	a4,0(a5)
}
80005882:	0001                	nop
80005884:	0141                	addi	sp,sp,16
80005886:	8082                	ret

Disassembly of section .text.qeiv2_release_counter:

80005888 <qeiv2_release_counter>:
 * @brief release counter.
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 */
static inline void qeiv2_release_counter(QEIV2_Type *qeiv2_x)
{
80005888:	1141                	addi	sp,sp,-16
8000588a:	c62a                	sw	a0,12(sp)
    qeiv2_x->CR &= ~QEIV2_CR_RSTCNT_MASK;
8000588c:	47b2                	lw	a5,12(sp)
8000588e:	439c                	lw	a5,0(a5)
80005890:	fef7f713          	andi	a4,a5,-17
80005894:	47b2                	lw	a5,12(sp)
80005896:	c398                	sw	a4,0(a5)
}
80005898:	0001                	nop
8000589a:	0141                	addi	sp,sp,16
8000589c:	8082                	ret

Disassembly of section .text.qeiv2_select_spd_tmr_register_content:

8000589e <qeiv2_select_spd_tmr_register_content>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] content @ref qeiv2_spd_tmr_content_t
 */
static inline void qeiv2_select_spd_tmr_register_content(QEIV2_Type *qeiv2_x, qeiv2_spd_tmr_content_t content)
{
8000589e:	1141                	addi	sp,sp,-16
800058a0:	c62a                	sw	a0,12(sp)
800058a2:	87ae                	mv	a5,a1
800058a4:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_RD_SEL_MASK) | QEIV2_CR_RD_SEL_SET(content);
800058a8:	47b2                	lw	a5,12(sp)
800058aa:	439c                	lw	a5,0(a5)
800058ac:	ff77f713          	andi	a4,a5,-9
800058b0:	00b14783          	lbu	a5,11(sp)
800058b4:	078e                	slli	a5,a5,0x3
800058b6:	8ba1                	andi	a5,a5,8
800058b8:	8f5d                	or	a4,a4,a5
800058ba:	47b2                	lw	a5,12(sp)
800058bc:	c398                	sw	a4,0(a5)
}
800058be:	0001                	nop
800058c0:	0141                	addi	sp,sp,16
800058c2:	8082                	ret

Disassembly of section .text.qeiv2_config_mode:

800058c4 <qeiv2_config_mode>:
#include "hpm_qeiv2_drv.h"
#include "hpm_enc_pos_drv.h"
#include <assert.h>

void qeiv2_config_mode(QEIV2_Type *qeiv2_x, qeiv2_mode_config_t *config)
{
800058c4:	1101                	addi	sp,sp,-32
800058c6:	ce06                	sw	ra,28(sp)
800058c8:	c62a                	sw	a0,12(sp)
800058ca:	c42e                	sw	a1,8(sp)
    qeiv2_reset_counter(qeiv2_x);
800058cc:	4532                	lw	a0,12(sp)
800058ce:	3755                	jal	80005872 <qeiv2_reset_counter>
    qeiv2_set_work_mode(qeiv2_x, config->work_mode);
800058d0:	47a2                	lw	a5,8(sp)
800058d2:	0007c783          	lbu	a5,0(a5)
800058d6:	85be                	mv	a1,a5
800058d8:	4532                	lw	a0,12(sp)
800058da:	415030ef          	jal	800094ee <qeiv2_set_work_mode>
    qeiv2_select_spd_tmr_register_content(qeiv2_x, config->spd_tmr_content_sel);
800058de:	47a2                	lw	a5,8(sp)
800058e0:	0017c783          	lbu	a5,1(a5)
800058e4:	85be                	mv	a1,a5
800058e6:	4532                	lw	a0,12(sp)
800058e8:	3f5d                	jal	8000589e <qeiv2_select_spd_tmr_register_content>
    qeiv2_config_z_phase_counter_mode(qeiv2_x, config->z_count_inc_mode);
800058ea:	47a2                	lw	a5,8(sp)
800058ec:	0027c783          	lbu	a5,2(a5)
800058f0:	85be                	mv	a1,a5
800058f2:	4532                	lw	a0,12(sp)
800058f4:	363030ef          	jal	80009456 <qeiv2_config_z_phase_counter_mode>
    qeiv2_config_phmax_phparam(qeiv2_x, config->phcnt_max);
800058f8:	47a2                	lw	a5,8(sp)
800058fa:	43dc                	lw	a5,4(a5)
800058fc:	85be                	mv	a1,a5
800058fe:	4532                	lw	a0,12(sp)
80005900:	3735                	jal	8000582c <qeiv2_config_phmax_phparam>
    qeiv2_config_z_phase_calibration(qeiv2_x, config->phcnt_idx, config->z_cali_enable, config->z_cali_ignore_ab);
80005902:	47a2                	lw	a5,8(sp)
80005904:	47d8                	lw	a4,12(a5)
80005906:	47a2                	lw	a5,8(sp)
80005908:	0087c603          	lbu	a2,8(a5)
8000590c:	47a2                	lw	a5,8(sp)
8000590e:	0097c783          	lbu	a5,9(a5)
80005912:	86be                	mv	a3,a5
80005914:	85ba                	mv	a1,a4
80005916:	4532                	lw	a0,12(sp)
80005918:	36f030ef          	jal	80009486 <qeiv2_config_z_phase_calibration>
    if (config->work_mode == qeiv2_work_mode_abz) {
8000591c:	47a2                	lw	a5,8(sp)
8000591e:	0007c783          	lbu	a5,0(a5)
80005922:	eb91                	bnez	a5,80005936 <.L33>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
80005924:	4785                	li	a5,1
80005926:	4705                	li	a4,1
80005928:	4681                	li	a3,0
8000592a:	4605                	li	a2,1
8000592c:	4585                	li	a1,1
8000592e:	4532                	lw	a0,12(sp)
80005930:	3e3030ef          	jal	80009512 <qeiv2_config_abz_uvw_signal_edge>
80005934:	a8a9                	j	8000598e <.L34>

80005936 <.L33>:
    } else if (config->work_mode == qeiv2_work_mode_pd) {
80005936:	47a2                	lw	a5,8(sp)
80005938:	0007c703          	lbu	a4,0(a5)
8000593c:	4785                	li	a5,1
8000593e:	00f71b63          	bne	a4,a5,80005954 <.L35>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, false, false, true, true);
80005942:	4785                	li	a5,1
80005944:	4705                	li	a4,1
80005946:	4681                	li	a3,0
80005948:	4601                	li	a2,0
8000594a:	4585                	li	a1,1
8000594c:	4532                	lw	a0,12(sp)
8000594e:	3c5030ef          	jal	80009512 <qeiv2_config_abz_uvw_signal_edge>
80005952:	a835                	j	8000598e <.L34>

80005954 <.L35>:
    } else if (config->work_mode == qeiv2_work_mode_ud) {
80005954:	47a2                	lw	a5,8(sp)
80005956:	0007c703          	lbu	a4,0(a5)
8000595a:	4789                	li	a5,2
8000595c:	00f71b63          	bne	a4,a5,80005972 <.L36>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, false, true, true);
80005960:	4785                	li	a5,1
80005962:	4705                	li	a4,1
80005964:	4681                	li	a3,0
80005966:	4605                	li	a2,1
80005968:	4585                	li	a1,1
8000596a:	4532                	lw	a0,12(sp)
8000596c:	3a7030ef          	jal	80009512 <qeiv2_config_abz_uvw_signal_edge>
80005970:	a839                	j	8000598e <.L34>

80005972 <.L36>:
    } else if (config->work_mode == qeiv2_work_mode_uvw) {
80005972:	47a2                	lw	a5,8(sp)
80005974:	0007c703          	lbu	a4,0(a5)
80005978:	478d                	li	a5,3
8000597a:	00f71a63          	bne	a4,a5,8000598e <.L34>
        qeiv2_config_abz_uvw_signal_edge(qeiv2_x, true, true, true, true, true);
8000597e:	4785                	li	a5,1
80005980:	4705                	li	a4,1
80005982:	4685                	li	a3,1
80005984:	4605                	li	a2,1
80005986:	4585                	li	a1,1
80005988:	4532                	lw	a0,12(sp)
8000598a:	389030ef          	jal	80009512 <qeiv2_config_abz_uvw_signal_edge>

8000598e <.L34>:
    } else {
        ;
    }
    qeiv2_release_counter(qeiv2_x);
8000598e:	4532                	lw	a0,12(sp)
80005990:	3de5                	jal	80005888 <qeiv2_release_counter>
}
80005992:	0001                	nop
80005994:	40f2                	lw	ra,28(sp)
80005996:	6105                	addi	sp,sp,32
80005998:	8082                	ret

Disassembly of section .text.qeiv2_config_filter:

8000599a <qeiv2_config_filter>:

    return status_success;
}

void qeiv2_config_filter(QEIV2_Type *qeiv2_x, qeiv2_filter_phase_t phase, bool outinv, qeiv2_filter_mode_t mode, bool sync, uint32_t filtlen)
{
8000599a:	1101                	addi	sp,sp,-32
8000599c:	c62a                	sw	a0,12(sp)
8000599e:	c23e                	sw	a5,4(sp)
800059a0:	87ae                	mv	a5,a1
800059a2:	00f105a3          	sb	a5,11(sp)
800059a6:	87b2                	mv	a5,a2
800059a8:	00f10523          	sb	a5,10(sp)
800059ac:	87b6                	mv	a5,a3
800059ae:	00f104a3          	sb	a5,9(sp)
800059b2:	87ba                	mv	a5,a4
800059b4:	00f10423          	sb	a5,8(sp)
    uint32_t len = filtlen;
800059b8:	4792                	lw	a5,4(sp)
800059ba:	ce3e                	sw	a5,28(sp)
    uint8_t shift;
    for (shift = 0; shift <= 7u; shift++) {
800059bc:	00010da3          	sb	zero,27(sp)
800059c0:	a00d                	j	800059e2 <.L81>

800059c2 <.L85>:
        if (shift > 0) {
800059c2:	01b14783          	lbu	a5,27(sp)
800059c6:	c781                	beqz	a5,800059ce <.L82>
            len >>= 1u;
800059c8:	47f2                	lw	a5,28(sp)
800059ca:	8385                	srli	a5,a5,0x1
800059cc:	ce3e                	sw	a5,28(sp)

800059ce <.L82>:
        }
        if (len <= 0x1FFu) {
800059ce:	4772                	lw	a4,28(sp)
800059d0:	1ff00793          	li	a5,511
800059d4:	00e7fd63          	bgeu	a5,a4,800059ee <.L87>
    for (shift = 0; shift <= 7u; shift++) {
800059d8:	01b14783          	lbu	a5,27(sp)
800059dc:	0785                	addi	a5,a5,1
800059de:	00f10da3          	sb	a5,27(sp)

800059e2 <.L81>:
800059e2:	01b14703          	lbu	a4,27(sp)
800059e6:	479d                	li	a5,7
800059e8:	fce7fde3          	bgeu	a5,a4,800059c2 <.L85>
800059ec:	a011                	j	800059f0 <.L84>

800059ee <.L87>:
            break;
800059ee:	0001                	nop

800059f0 <.L84>:
        }
    }
    if (len > 0x1FFu) {
800059f0:	4772                	lw	a4,28(sp)
800059f2:	1ff00793          	li	a5,511
800059f6:	00e7f863          	bgeu	a5,a4,80005a06 <.L86>
        len = 0x1FFu;
800059fa:	1ff00793          	li	a5,511
800059fe:	ce3e                	sw	a5,28(sp)
        shift = 7u;
80005a00:	479d                	li	a5,7
80005a02:	00f10da3          	sb	a5,27(sp)

80005a06 <.L86>:
    }

    qeiv2_x->FILT_CFG[phase] =
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
80005a06:	00a14783          	lbu	a5,10(sp)
80005a0a:	01079713          	slli	a4,a5,0x10
80005a0e:	67c1                	lui	a5,0x10
80005a10:	8f7d                	and	a4,a4,a5
80005a12:	00914783          	lbu	a5,9(sp)
80005a16:	07b6                	slli	a5,a5,0xd
80005a18:	0807c7b3          	zext.h	a5,a5
80005a1c:	8f5d                	or	a4,a4,a5
80005a1e:	00814783          	lbu	a5,8(sp)
80005a22:	00c79693          	slli	a3,a5,0xc
80005a26:	6785                	lui	a5,0x1
80005a28:	8ff5                	and	a5,a5,a3
80005a2a:	00f766b3          	or	a3,a4,a5
80005a2e:	01b14783          	lbu	a5,27(sp)
80005a32:	00979713          	slli	a4,a5,0x9
80005a36:	47f2                	lw	a5,28(sp)
80005a38:	8f5d                	or	a4,a4,a5
80005a3a:	6785                	lui	a5,0x1
80005a3c:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80005a3e:	8f7d                	and	a4,a4,a5
    qeiv2_x->FILT_CFG[phase] =
80005a40:	00b14783          	lbu	a5,11(sp)
        QEIV2_FILT_CFG_OUTINV_SET(outinv) | QEIV2_FILT_CFG_MODE_SET(mode) | QEIV2_FILT_CFG_SYNCEN_SET(sync) | QEIV2_FILT_CFG_FILTLEN_SET(((shift << 9u) | len));
80005a44:	8f55                	or	a4,a4,a3
    qeiv2_x->FILT_CFG[phase] =
80005a46:	46b2                	lw	a3,12(sp)
80005a48:	02478793          	addi	a5,a5,36
80005a4c:	078a                	slli	a5,a5,0x2
80005a4e:	97b6                	add	a5,a5,a3
80005a50:	c398                	sw	a4,0(a5)
}
80005a52:	0001                	nop
80005a54:	6105                	addi	sp,sp,32
80005a56:	8082                	ret

Disassembly of section .text.hpm_mcl_abz_get_theta:

80005a58 <hpm_mcl_abz_get_theta>:
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
#include "hpm_qeiv2_drv.h"
#endif

hpm_mcl_stat_t hpm_mcl_abz_get_theta(void *qei_base, uint32_t phase_count, float deta_theta, float *theta)
{
80005a58:	7179                	addi	sp,sp,-48
80005a5a:	d606                	sw	ra,44(sp)
80005a5c:	c62a                	sw	a0,12(sp)
80005a5e:	c42e                	sw	a1,8(sp)
80005a60:	e22a                	fsw	fa0,4(sp)
80005a62:	c032                	sw	a2,0(sp)
    uint32_t  pos;
    float angle = 0.0;
80005a64:	ce02                	sw	zero,28(sp)

    MCL_ASSERT_OPT(theta != NULL, mcl_invalid_pointer);
80005a66:	4782                	lw	a5,0(sp)
80005a68:	ef91                	bnez	a5,80005a84 <.L6>
80005a6a:	46d1                	li	a3,20
80005a6c:	800037b7          	lui	a5,0x80003
80005a70:	32478613          	addi	a2,a5,804 # 80003324 <.LC0>
80005a74:	458d                	li	a1,3
80005a76:	800037b7          	lui	a5,0x80003
80005a7a:	37078513          	addi	a0,a5,880 # 80003370 <.LC1>
80005a7e:	2799                	jal	800061c4 <printf>
80005a80:	478d                	li	a5,3
80005a82:	a02d                	j	80005aac <.L7>

80005a84 <.L6>:
#ifdef HPMSOC_HAS_HPMSDK_QEI
    pos = qei_get_current_phase_phcnt((QEI_Type *)qei_base);
#endif
#ifdef HPMSOC_HAS_HPMSDK_QEIV2
    pos = qeiv2_get_current_phase_phcnt((QEIV2_Type *)qei_base);
80005a84:	4532                	lw	a0,12(sp)
80005a86:	429030ef          	jal	800096ae <qeiv2_get_current_phase_phcnt>
80005a8a:	cc2a                	sw	a0,24(sp)
#endif
    angle = pos % phase_count;
80005a8c:	4762                	lw	a4,24(sp)
80005a8e:	47a2                	lw	a5,8(sp)
80005a90:	02f777b3          	remu	a5,a4,a5
80005a94:	d017f7d3          	fcvt.s.wu	fa5,a5
80005a98:	ee3e                	fsw	fa5,28(sp)
    angle *= deta_theta;
80005a9a:	6772                	flw	fa4,28(sp)
80005a9c:	6792                	flw	fa5,4(sp)
80005a9e:	10f777d3          	fmul.s	fa5,fa4,fa5
80005aa2:	ee3e                	fsw	fa5,28(sp)
    *theta = angle;
80005aa4:	4782                	lw	a5,0(sp)
80005aa6:	67f2                	flw	fa5,28(sp)
80005aa8:	e39c                	fsw	fa5,0(a5)

    return mcl_success;
80005aaa:	4781                	li	a5,0

80005aac <.L7>:
}
80005aac:	853e                	mv	a0,a5
80005aae:	50b2                	lw	ra,44(sp)
80005ab0:	6145                	addi	sp,sp,48
80005ab2:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_xtoa:

80005ab4 <__SEGGER_RTL_xtoa>:
80005ab4:	882e                	mv	a6,a1
80005ab6:	ca91                	beqz	a3,80005aca <__SEGGER_RTL_xtoa+0x16>
80005ab8:	00180693          	addi	a3,a6,1
80005abc:	02d00593          	li	a1,45
80005ac0:	00b80023          	sb	a1,0(a6)
80005ac4:	40a00533          	neg	a0,a0
80005ac8:	a011                	j	80005acc <__SEGGER_RTL_xtoa+0x18>
80005aca:	86c2                	mv	a3,a6
80005acc:	ffe68713          	addi	a4,a3,-2 # f3fffffe <__AHB_SRAM_segment_end__+0x3df7ffe>
80005ad0:	48a5                	li	a7,9
80005ad2:	85aa                	mv	a1,a0
80005ad4:	02c55533          	divu	a0,a0,a2
80005ad8:	02c507b3          	mul	a5,a0,a2
80005adc:	40f587b3          	sub	a5,a1,a5
80005ae0:	00f8e563          	bltu	a7,a5,80005aea <__SEGGER_RTL_xtoa+0x36>
80005ae4:	03078793          	addi	a5,a5,48
80005ae8:	a019                	j	80005aee <__SEGGER_RTL_xtoa+0x3a>
80005aea:	05778793          	addi	a5,a5,87
80005aee:	00f70123          	sb	a5,2(a4) # 80000002 <_extram_size+0x7e000002>
80005af2:	0705                	addi	a4,a4,1
80005af4:	fcc5ffe3          	bgeu	a1,a2,80005ad2 <__SEGGER_RTL_xtoa+0x1e>
80005af8:	00070123          	sb	zero,2(a4)
80005afc:	0006c503          	lbu	a0,0(a3)
80005b00:	85ba                	mv	a1,a4
80005b02:	00174603          	lbu	a2,1(a4)
80005b06:	00a700a3          	sb	a0,1(a4)
80005b0a:	00168513          	addi	a0,a3,1
80005b0e:	00c68023          	sb	a2,0(a3)
80005b12:	177d                	addi	a4,a4,-1
80005b14:	86aa                	mv	a3,a0
80005b16:	feb563e3          	bltu	a0,a1,80005afc <__SEGGER_RTL_xtoa+0x48>
80005b1a:	8542                	mv	a0,a6
80005b1c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_X_assert:

80005b1e <__SEGGER_RTL_X_assert>:
80005b1e:	1101                	addi	sp,sp,-32
80005b20:	ce06                	sw	ra,28(sp)
80005b22:	cc22                	sw	s0,24(sp)
80005b24:	ca26                	sw	s1,20(sp)
80005b26:	86b2                	mv	a3,a2
80005b28:	842e                	mv	s0,a1
80005b2a:	84aa                	mv	s1,a0
80005b2c:	004c                	addi	a1,sp,4
80005b2e:	4629                	li	a2,10
80005b30:	8536                	mv	a0,a3
80005b32:	3ef030ef          	jal	80009720 <itoa>
80005b36:	8522                	mv	a0,s0
80005b38:	473030ef          	jal	800097aa <__SEGGER_RTL_puts_no_nl>
80005b3c:	8000a537          	lui	a0,0x8000a
80005b40:	49f50513          	addi	a0,a0,1183 # 8000a49f <.L.str>
80005b44:	467030ef          	jal	800097aa <__SEGGER_RTL_puts_no_nl>
80005b48:	0048                	addi	a0,sp,4
80005b4a:	461030ef          	jal	800097aa <__SEGGER_RTL_puts_no_nl>
80005b4e:	80003537          	lui	a0,0x80003
80005b52:	5a750513          	addi	a0,a0,1447 # 800035a7 <.L.str.1>
80005b56:	455030ef          	jal	800097aa <__SEGGER_RTL_puts_no_nl>
80005b5a:	8526                	mv	a0,s1
80005b5c:	44f030ef          	jal	800097aa <__SEGGER_RTL_puts_no_nl>
80005b60:	8000a537          	lui	a0,0x8000a
80005b64:	4a150513          	addi	a0,a0,1185 # 8000a4a1 <.L.str.2>
80005b68:	443030ef          	jal	800097aa <__SEGGER_RTL_puts_no_nl>
80005b6c:	3e1030ef          	jal	8000974c <abort>

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_DFL:

80005b70 <__SEGGER_RTL_SIGNAL_SIG_DFL>:
80005b70:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_ERR:

80005b72 <__SEGGER_RTL_SIGNAL_SIG_ERR>:
80005b72:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_SIGNAL_SIG_IGN:

80005b74 <__SEGGER_RTL_SIGNAL_SIG_IGN>:
80005b74:	8082                	ret

Disassembly of section .text.libc.__floatundisf:

80005b76 <__floatundisf>:
80005b76:	e581                	bnez	a1,80005b7e <.L__floatundisf_big>
80005b78:	d0157553          	fcvt.s.wu	fa0,a0
80005b7c:	8082                	ret

80005b7e <.L__floatundisf_big>:
80005b7e:	c9ad                	beqz	a1,80005bf0 <.L__floatundisf_high_word_zero>
80005b80:	4701                	li	a4,0
80005b82:	0105d693          	srli	a3,a1,0x10
80005b86:	e299                	bnez	a3,80005b8c <.Ltmp30>
80005b88:	0741                	addi	a4,a4,16
80005b8a:	05c2                	slli	a1,a1,0x10

80005b8c <.Ltmp30>:
80005b8c:	0185d693          	srli	a3,a1,0x18
80005b90:	e299                	bnez	a3,80005b96 <.Ltmp31>
80005b92:	0721                	addi	a4,a4,8
80005b94:	05a2                	slli	a1,a1,0x8

80005b96 <.Ltmp31>:
80005b96:	01c5d693          	srli	a3,a1,0x1c
80005b9a:	e299                	bnez	a3,80005ba0 <.Ltmp32>
80005b9c:	0711                	addi	a4,a4,4
80005b9e:	0592                	slli	a1,a1,0x4

80005ba0 <.Ltmp32>:
80005ba0:	01e5d693          	srli	a3,a1,0x1e
80005ba4:	e299                	bnez	a3,80005baa <.Ltmp33>
80005ba6:	0709                	addi	a4,a4,2
80005ba8:	058a                	slli	a1,a1,0x2

80005baa <.Ltmp33>:
80005baa:	0005c463          	bltz	a1,80005bb2 <.Ltmp34>
80005bae:	0705                	addi	a4,a4,1
80005bb0:	0586                	slli	a1,a1,0x1

80005bb2 <.Ltmp34>:
80005bb2:	fff74613          	not	a2,a4
80005bb6:	00c556b3          	srl	a3,a0,a2
80005bba:	8285                	srli	a3,a3,0x1
80005bbc:	8dd5                	or	a1,a1,a3
80005bbe:	00e51533          	sll	a0,a0,a4
80005bc2:	0be60613          	addi	a2,a2,190
80005bc6:	00a03533          	snez	a0,a0
80005bca:	8dc9                	or	a1,a1,a0

80005bcc <.L__floatundisf_round_and_pack>:
80005bcc:	065e                	slli	a2,a2,0x17
80005bce:	0085d513          	srli	a0,a1,0x8
80005bd2:	05de                	slli	a1,a1,0x17
80005bd4:	0005a333          	sltz	t1,a1
80005bd8:	95ae                	add	a1,a1,a1
80005bda:	959a                	add	a1,a1,t1
80005bdc:	0005d663          	bgez	a1,80005be8 <.L__floatundisf_round_down>
80005be0:	95ae                	add	a1,a1,a1
80005be2:	00b035b3          	snez	a1,a1
80005be6:	952e                	add	a0,a0,a1

80005be8 <.L__floatundisf_round_down>:
80005be8:	9532                	add	a0,a0,a2

80005bea <.L__floatundisf_done>:
80005bea:	f0050553          	fmv.w.x	fa0,a0
80005bee:	8082                	ret

80005bf0 <.L__floatundisf_high_word_zero>:
80005bf0:	dd6d                	beqz	a0,80005bea <.L__floatundisf_done>
80005bf2:	09d00613          	li	a2,157
80005bf6:	01055693          	srli	a3,a0,0x10
80005bfa:	e299                	bnez	a3,80005c00 <.Ltmp35>
80005bfc:	0542                	slli	a0,a0,0x10
80005bfe:	1641                	addi	a2,a2,-16

80005c00 <.Ltmp35>:
80005c00:	01855693          	srli	a3,a0,0x18
80005c04:	e299                	bnez	a3,80005c0a <.Ltmp36>
80005c06:	0522                	slli	a0,a0,0x8
80005c08:	1661                	addi	a2,a2,-8

80005c0a <.Ltmp36>:
80005c0a:	01c55693          	srli	a3,a0,0x1c
80005c0e:	e299                	bnez	a3,80005c14 <.Ltmp37>
80005c10:	0512                	slli	a0,a0,0x4
80005c12:	1671                	addi	a2,a2,-4

80005c14 <.Ltmp37>:
80005c14:	01e55693          	srli	a3,a0,0x1e
80005c18:	e299                	bnez	a3,80005c1e <.Ltmp38>
80005c1a:	050a                	slli	a0,a0,0x2
80005c1c:	1679                	addi	a2,a2,-2

80005c1e <.Ltmp38>:
80005c1e:	00054463          	bltz	a0,80005c26 <.Ltmp39>
80005c22:	0506                	slli	a0,a0,0x1
80005c24:	167d                	addi	a2,a2,-1

80005c26 <.Ltmp39>:
80005c26:	85aa                	mv	a1,a0
80005c28:	4501                	li	a0,0
80005c2a:	b74d                	j	80005bcc <.L__floatundisf_round_and_pack>

Disassembly of section .text.libc.__extendsfdf2:

80005c2c <__extendsfdf2>:
80005c2c:	e0050553          	fmv.x.w	a0,fa0
80005c30:	00151293          	slli	t0,a0,0x1
80005c34:	010006b7          	lui	a3,0x1000
80005c38:	02d2ea63          	bltu	t0,a3,80005c6c <.L__extendsfdf2_subnormal>
80005c3c:	0042d593          	srli	a1,t0,0x4
80005c40:	38000637          	lui	a2,0x38000
80005c44:	95b2                	add	a1,a1,a2
80005c46:	01f55693          	srli	a3,a0,0x1f
80005c4a:	06fe                	slli	a3,a3,0x1f
80005c4c:	8dd5                	or	a1,a1,a3
80005c4e:	0576                	slli	a0,a0,0x1d
80005c50:	ff0006b7          	lui	a3,0xff000
80005c54:	00d2f363          	bgeu	t0,a3,80005c5a <.L__extendsfdf2_inf_nan>
80005c58:	8082                	ret

80005c5a <.L__extendsfdf2_inf_nan>:
80005c5a:	38000637          	lui	a2,0x38000
80005c5e:	95b2                	add	a1,a1,a2
80005c60:	00d28563          	beq	t0,a3,80005c6a <.L__extendsfdf2_ret>
80005c64:	00080637          	lui	a2,0x80
80005c68:	8dd1                	or	a1,a1,a2

80005c6a <.L__extendsfdf2_ret>:
80005c6a:	8082                	ret

80005c6c <.L__extendsfdf2_subnormal>:
80005c6c:	01f55593          	srli	a1,a0,0x1f
80005c70:	05fe                	slli	a1,a1,0x1f
80005c72:	4501                	li	a0,0
80005c74:	8082                	ret

Disassembly of section .text.libc.__truncdfsf2:

80005c76 <__truncdfsf2>:
80005c76:	00159693          	slli	a3,a1,0x1
80005c7a:	82d5                	srli	a3,a3,0x15
80005c7c:	7ff00613          	li	a2,2047
80005c80:	04c68a63          	beq	a3,a2,80005cd4 <.L__truncdfsf2_inf_nan>
80005c84:	c8068693          	addi	a3,a3,-896 # fefffc80 <__AHB_SRAM_segment_end__+0xedf7c80>
80005c88:	04d05063          	blez	a3,80005cc8 <.L__truncdfsf2_underflow>
80005c8c:	0ff00613          	li	a2,255
80005c90:	04c6f663          	bgeu	a3,a2,80005cdc <.L__truncdfsf2_inf>
80005c94:	06de                	slli	a3,a3,0x17
80005c96:	01f5d613          	srli	a2,a1,0x1f
80005c9a:	067e                	slli	a2,a2,0x1f
80005c9c:	8ed1                	or	a3,a3,a2
80005c9e:	05b2                	slli	a1,a1,0xc
80005ca0:	01455613          	srli	a2,a0,0x14
80005ca4:	8dd1                	or	a1,a1,a2
80005ca6:	81a5                	srli	a1,a1,0x9
80005ca8:	00251613          	slli	a2,a0,0x2
80005cac:	00062733          	sltz	a4,a2
80005cb0:	9632                	add	a2,a2,a2
80005cb2:	000627b3          	sltz	a5,a2
80005cb6:	9632                	add	a2,a2,a2
80005cb8:	963a                	add	a2,a2,a4
80005cba:	c211                	beqz	a2,80005cbe <.L__truncdfsf2_no_round_tie>
80005cbc:	95be                	add	a1,a1,a5

80005cbe <.L__truncdfsf2_no_round_tie>:
80005cbe:	00d58533          	add	a0,a1,a3
80005cc2:	f0050553          	fmv.w.x	fa0,a0
80005cc6:	8082                	ret

80005cc8 <.L__truncdfsf2_underflow>:
80005cc8:	01f5d513          	srli	a0,a1,0x1f
80005ccc:	057e                	slli	a0,a0,0x1f
80005cce:	f0050553          	fmv.w.x	fa0,a0
80005cd2:	8082                	ret

80005cd4 <.L__truncdfsf2_inf_nan>:
80005cd4:	00c59693          	slli	a3,a1,0xc
80005cd8:	8ec9                	or	a3,a3,a0
80005cda:	ea91                	bnez	a3,80005cee <.L__truncdfsf2_nan>

80005cdc <.L__truncdfsf2_inf>:
80005cdc:	81fd                	srli	a1,a1,0x1f
80005cde:	05fe                	slli	a1,a1,0x1f
80005ce0:	7f800537          	lui	a0,0x7f800
80005ce4:	8d4d                	or	a0,a0,a1
80005ce6:	4581                	li	a1,0
80005ce8:	f0050553          	fmv.w.x	fa0,a0
80005cec:	8082                	ret

80005cee <.L__truncdfsf2_nan>:
80005cee:	800006b7          	lui	a3,0x80000
80005cf2:	00d5f633          	and	a2,a1,a3
80005cf6:	058e                	slli	a1,a1,0x3
80005cf8:	8175                	srli	a0,a0,0x1d
80005cfa:	8d4d                	or	a0,a0,a1
80005cfc:	0506                	slli	a0,a0,0x1
80005cfe:	8105                	srli	a0,a0,0x1
80005d00:	8d51                	or	a0,a0,a2
80005d02:	82a5                	srli	a3,a3,0x9
80005d04:	8d55                	or	a0,a0,a3
80005d06:	f0050553          	fmv.w.x	fa0,a0
80005d0a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnan:

80005d0c <__SEGGER_RTL_float32_isnan>:
80005d0c:	e0051553          	fclass.s	a0,fa0
80005d10:	30057513          	andi	a0,a0,768
80005d14:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isinf:

80005d16 <__SEGGER_RTL_float32_isinf>:
80005d16:	e0051553          	fclass.s	a0,fa0
80005d1a:	08157513          	andi	a0,a0,129
80005d1e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_isnormal:

80005d20 <__SEGGER_RTL_float32_isnormal>:
80005d20:	e0051553          	fclass.s	a0,fa0
80005d24:	04257513          	andi	a0,a0,66
80005d28:	8082                	ret

Disassembly of section .text.libc.frexpf:

80005d2a <frexpf>:
80005d2a:	e00505d3          	fmv.x.w	a1,fa0
80005d2e:	0175d613          	srli	a2,a1,0x17
80005d32:	0ff67613          	zext.b	a2,a2
80005d36:	0ff00693          	li	a3,255
80005d3a:	00d60363          	beq	a2,a3,80005d40 <frexpf+0x16>
80005d3e:	e601                	bnez	a2,80005d46 <frexpf+0x1c>
80005d40:	00052023          	sw	zero,0(a0) # 7f800000 <_extram_size+0x7d800000>
80005d44:	8082                	ret
80005d46:	f8260613          	addi	a2,a2,-126 # 7ff82 <__DLM_segment_size__+0x3ff82>
80005d4a:	c110                	sw	a2,0(a0)
80005d4c:	80800537          	lui	a0,0x80800
80005d50:	157d                	addi	a0,a0,-1 # 807fffff <__FLASH_segment_used_end__+0x7f4fb7>
80005d52:	8d6d                	and	a0,a0,a1
80005d54:	3f0005b7          	lui	a1,0x3f000
80005d58:	8d4d                	or	a0,a0,a1
80005d5a:	f0050553          	fmv.w.x	fa0,a0
80005d5e:	8082                	ret

Disassembly of section .text.libc.fmodf:

80005d60 <fmodf>:
80005d60:	e0051553          	fclass.s	a0,fa0
80005d64:	3bf57593          	andi	a1,a0,959
80005d68:	e1e5                	bnez	a1,80005e48 <fmodf+0xe8>
80005d6a:	e00595d3          	fclass.s	a1,fa1
80005d6e:	3bf5f593          	andi	a1,a1,959
80005d72:	e9f9                	bnez	a1,80005e48 <fmodf+0xe8>
80005d74:	e0058653          	fmv.x.w	a2,fa1
80005d78:	e0050753          	fmv.x.w	a4,fa0
80005d7c:	80000537          	lui	a0,0x80000
80005d80:	00171593          	slli	a1,a4,0x1
80005d84:	0015d693          	srli	a3,a1,0x1
80005d88:	00a77833          	and	a6,a4,a0
80005d8c:	0cd67963          	bgeu	a2,a3,80005e5e <fmodf+0xfe>
80005d90:	008007b7          	lui	a5,0x800
80005d94:	81e1                	srli	a1,a1,0x18
80005d96:	fff78513          	addi	a0,a5,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005d9a:	c589                	beqz	a1,80005da4 <fmodf+0x44>
80005d9c:	00a776b3          	and	a3,a4,a0
80005da0:	8edd                	or	a3,a3,a5
80005da2:	a831                	j	80005dbe <fmodf+0x5e>
80005da4:	0176d593          	srli	a1,a3,0x17
80005da8:	e991                	bnez	a1,80005dbc <fmodf+0x5c>
80005daa:	8736                	mv	a4,a3
80005dac:	00171693          	slli	a3,a4,0x1
80005db0:	01675793          	srli	a5,a4,0x16
80005db4:	15fd                	addi	a1,a1,-1 # 3effffff <_extram_size+0x3cffffff>
80005db6:	8736                	mv	a4,a3
80005db8:	dbf5                	beqz	a5,80005dac <fmodf+0x4c>
80005dba:	a011                	j	80005dbe <fmodf+0x5e>
80005dbc:	4581                	li	a1,0
80005dbe:	00161713          	slli	a4,a2,0x1
80005dc2:	8361                	srli	a4,a4,0x18
80005dc4:	c711                	beqz	a4,80005dd0 <fmodf+0x70>
80005dc6:	8d71                	and	a0,a0,a2
80005dc8:	00800637          	lui	a2,0x800
80005dcc:	8e49                	or	a2,a2,a0
80005dce:	a829                	j	80005de8 <fmodf+0x88>
80005dd0:	4701                	li	a4,0
80005dd2:	01765513          	srli	a0,a2,0x17
80005dd6:	e909                	bnez	a0,80005de8 <fmodf+0x88>
80005dd8:	87b2                	mv	a5,a2
80005dda:	00179613          	slli	a2,a5,0x1
80005dde:	0167d513          	srli	a0,a5,0x16
80005de2:	177d                	addi	a4,a4,-1
80005de4:	87b2                	mv	a5,a2
80005de6:	d975                	beqz	a0,80005dda <fmodf+0x7a>
80005de8:	02b75063          	bge	a4,a1,80005e08 <fmodf+0xa8>
80005dec:	40c687b3          	sub	a5,a3,a2
80005df0:	0007c563          	bltz	a5,80005dfa <fmodf+0x9a>
80005df4:	02c68063          	beq	a3,a2,80005e14 <fmodf+0xb4>
80005df8:	a011                	j	80005dfc <fmodf+0x9c>
80005dfa:	87b6                	mv	a5,a3
80005dfc:	15fd                	addi	a1,a1,-1
80005dfe:	00179693          	slli	a3,a5,0x1
80005e02:	feb745e3          	blt	a4,a1,80005dec <fmodf+0x8c>
80005e06:	85ba                	mv	a1,a4
80005e08:	40c68733          	sub	a4,a3,a2
80005e0c:	00074763          	bltz	a4,80005e1a <fmodf+0xba>
80005e10:	00c69663          	bne	a3,a2,80005e1c <fmodf+0xbc>
80005e14:	f0080553          	fmv.w.x	fa0,a6
80005e18:	8082                	ret
80005e1a:	8736                	mv	a4,a3
80005e1c:	01775513          	srli	a0,a4,0x17
80005e20:	e909                	bnez	a0,80005e32 <fmodf+0xd2>
80005e22:	00171613          	slli	a2,a4,0x1
80005e26:	01675513          	srli	a0,a4,0x16
80005e2a:	15fd                	addi	a1,a1,-1
80005e2c:	8732                	mv	a4,a2
80005e2e:	d975                	beqz	a0,80005e22 <fmodf+0xc2>
80005e30:	a011                	j	80005e34 <fmodf+0xd4>
80005e32:	863a                	mv	a2,a4
80005e34:	02b05863          	blez	a1,80005e64 <fmodf+0x104>
80005e38:	fff58693          	addi	a3,a1,-1
80005e3c:	06de                	slli	a3,a3,0x17
80005e3e:	96c2                	add	a3,a3,a6
80005e40:	9636                	add	a2,a2,a3
80005e42:	f0060553          	fmv.w.x	fa0,a2
80005e46:	8082                	ret
80005e48:	30057593          	andi	a1,a0,768
80005e4c:	fded                	bnez	a1,80005e46 <fmodf+0xe6>
80005e4e:	e00595d3          	fclass.s	a1,fa1
80005e52:	3005f613          	andi	a2,a1,768
80005e56:	ce09                	beqz	a2,80005e70 <fmodf+0x110>
80005e58:	20b58553          	fmv.s	fa0,fa1
80005e5c:	8082                	ret
80005e5e:	fad60be3          	beq	a2,a3,80005e14 <fmodf+0xb4>
80005e62:	b7d5                	j	80005e46 <fmodf+0xe6>
80005e64:	4681                	li	a3,0
80005e66:	4505                	li	a0,1
80005e68:	8d0d                	sub	a0,a0,a1
80005e6a:	00a65633          	srl	a2,a2,a0
80005e6e:	b7f9                	j	80005e3c <fmodf+0xdc>
80005e70:	f00007d3          	fmv.w.x	fa5,zero
80005e74:	a0f52653          	feq.s	a2,fa0,fa5
80005e78:	c601                	beqz	a2,80005e80 <fmodf+0x120>
80005e7a:	a0f5a653          	feq.s	a2,fa1,fa5
80005e7e:	d661                	beqz	a2,80005e46 <fmodf+0xe6>
80005e80:	08157513          	andi	a0,a0,129
80005e84:	c511                	beqz	a0,80005e90 <fmodf+0x130>
80005e86:	7fc00537          	lui	a0,0x7fc00
80005e8a:	f0050553          	fmv.w.x	fa0,a0
80005e8e:	8082                	ret
80005e90:	0815f513          	andi	a0,a1,129
80005e94:	f94d                	bnez	a0,80005e46 <fmodf+0xe6>
80005e96:	e0058553          	fmv.x.w	a0,fa1
80005e9a:	0506                	slli	a0,a0,0x1
80005e9c:	00155613          	srli	a2,a0,0x1
80005ea0:	ec061ce3          	bnez	a2,80005d78 <fmodf+0x18>
80005ea4:	b7cd                	j	80005e86 <fmodf+0x126>

Disassembly of section .text.libc.abs:

80005ea6 <abs>:
80005ea6:	41f55593          	srai	a1,a0,0x1f
80005eaa:	8d2d                	xor	a0,a0,a1
80005eac:	8d0d                	sub	a0,a0,a1
80005eae:	8082                	ret

Disassembly of section .text.libc.memcpy:

80005eb0 <memcpy>:
80005eb0:	c251                	beqz	a2,80005f34 <.Lmemcpy_done>
80005eb2:	87aa                	mv	a5,a0
80005eb4:	00b546b3          	xor	a3,a0,a1
80005eb8:	06fa                	slli	a3,a3,0x1e
80005eba:	e2bd                	bnez	a3,80005f20 <.Lmemcpy_byte_copy>
80005ebc:	01e51693          	slli	a3,a0,0x1e
80005ec0:	ce81                	beqz	a3,80005ed8 <.Lmemcpy_aligned>

80005ec2 <.Lmemcpy_word_align>:
80005ec2:	00058683          	lb	a3,0(a1)
80005ec6:	00d50023          	sb	a3,0(a0) # 7fc00000 <_extram_size+0x7dc00000>
80005eca:	0585                	addi	a1,a1,1
80005ecc:	0505                	addi	a0,a0,1
80005ece:	167d                	addi	a2,a2,-1 # 7fffff <__DLM_segment_end__+0x5bffff>
80005ed0:	c22d                	beqz	a2,80005f32 <.Lmemcpy_memcpy_end>
80005ed2:	01e51693          	slli	a3,a0,0x1e
80005ed6:	f6f5                	bnez	a3,80005ec2 <.Lmemcpy_word_align>

80005ed8 <.Lmemcpy_aligned>:
80005ed8:	02000693          	li	a3,32
80005edc:	02d66763          	bltu	a2,a3,80005f0a <.Lmemcpy_word_copy>

80005ee0 <.Lmemcpy_aligned_block_copy_loop>:
80005ee0:	4198                	lw	a4,0(a1)
80005ee2:	c118                	sw	a4,0(a0)
80005ee4:	41d8                	lw	a4,4(a1)
80005ee6:	c158                	sw	a4,4(a0)
80005ee8:	4598                	lw	a4,8(a1)
80005eea:	c518                	sw	a4,8(a0)
80005eec:	45d8                	lw	a4,12(a1)
80005eee:	c558                	sw	a4,12(a0)
80005ef0:	4998                	lw	a4,16(a1)
80005ef2:	c918                	sw	a4,16(a0)
80005ef4:	49d8                	lw	a4,20(a1)
80005ef6:	c958                	sw	a4,20(a0)
80005ef8:	4d98                	lw	a4,24(a1)
80005efa:	cd18                	sw	a4,24(a0)
80005efc:	4dd8                	lw	a4,28(a1)
80005efe:	cd58                	sw	a4,28(a0)
80005f00:	9536                	add	a0,a0,a3
80005f02:	95b6                	add	a1,a1,a3
80005f04:	8e15                	sub	a2,a2,a3
80005f06:	fcd67de3          	bgeu	a2,a3,80005ee0 <.Lmemcpy_aligned_block_copy_loop>

80005f0a <.Lmemcpy_word_copy>:
80005f0a:	c605                	beqz	a2,80005f32 <.Lmemcpy_memcpy_end>
80005f0c:	4691                	li	a3,4
80005f0e:	00d66963          	bltu	a2,a3,80005f20 <.Lmemcpy_byte_copy>

80005f12 <.Lmemcpy_word_copy_loop>:
80005f12:	4198                	lw	a4,0(a1)
80005f14:	c118                	sw	a4,0(a0)
80005f16:	9536                	add	a0,a0,a3
80005f18:	95b6                	add	a1,a1,a3
80005f1a:	8e15                	sub	a2,a2,a3
80005f1c:	fed67be3          	bgeu	a2,a3,80005f12 <.Lmemcpy_word_copy_loop>

80005f20 <.Lmemcpy_byte_copy>:
80005f20:	ca09                	beqz	a2,80005f32 <.Lmemcpy_memcpy_end>

80005f22 <.Lmemcpy_byte_copy_loop>:
80005f22:	00058703          	lb	a4,0(a1)
80005f26:	00e50023          	sb	a4,0(a0)
80005f2a:	0585                	addi	a1,a1,1
80005f2c:	0505                	addi	a0,a0,1
80005f2e:	167d                	addi	a2,a2,-1
80005f30:	fa6d                	bnez	a2,80005f22 <.Lmemcpy_byte_copy_loop>

80005f32 <.Lmemcpy_memcpy_end>:
80005f32:	853e                	mv	a0,a5

80005f34 <.Lmemcpy_done>:
80005f34:	8082                	ret

Disassembly of section .text.libc.strnlen:

80005f36 <strnlen>:
80005f36:	cda9                	beqz	a1,80005f90 <strnlen+0x5a>
80005f38:	00054603          	lbu	a2,0(a0)
80005f3c:	ca31                	beqz	a2,80005f90 <strnlen+0x5a>
80005f3e:	ffc57713          	andi	a4,a0,-4
80005f42:	00357613          	andi	a2,a0,3
80005f46:	00351693          	slli	a3,a0,0x3
80005f4a:	95b2                	add	a1,a1,a2
80005f4c:	4310                	lw	a2,0(a4)
80005f4e:	57fd                	li	a5,-1
80005f50:	00d796b3          	sll	a3,a5,a3
80005f54:	fff6c693          	not	a3,a3
80005f58:	4791                	li	a5,4
80005f5a:	8ed1                	or	a3,a3,a2
80005f5c:	02f5ed63          	bltu	a1,a5,80005f96 <strnlen+0x60>
80005f60:	01010637          	lui	a2,0x1010
80005f64:	808087b7          	lui	a5,0x80808
80005f68:	10060893          	addi	a7,a2,256 # 1010100 <_flash_size+0x10100>
80005f6c:	08078793          	addi	a5,a5,128 # 80808080 <__FLASH_segment_used_end__+0x7fd038>
80005f70:	480d                	li	a6,3
80005f72:	863a                	mv	a2,a4
80005f74:	40d88733          	sub	a4,a7,a3
80005f78:	8f55                	or	a4,a4,a3
80005f7a:	8f7d                	and	a4,a4,a5
80005f7c:	00f71c63          	bne	a4,a5,80005f94 <strnlen+0x5e>
80005f80:	4254                	lw	a3,4(a2)
80005f82:	00460713          	addi	a4,a2,4
80005f86:	15f1                	addi	a1,a1,-4
80005f88:	863a                	mv	a2,a4
80005f8a:	feb865e3          	bltu	a6,a1,80005f74 <strnlen+0x3e>
80005f8e:	a021                	j	80005f96 <strnlen+0x60>
80005f90:	4501                	li	a0,0
80005f92:	8082                	ret
80005f94:	8732                	mv	a4,a2
80005f96:	0ff6f613          	zext.b	a2,a3
80005f9a:	c215                	beqz	a2,80005fbe <strnlen+0x88>
80005f9c:	6641                	lui	a2,0x10
80005f9e:	f0060613          	addi	a2,a2,-256 # ff00 <__FLASH_segment_used_size__+0x7eb8>
80005fa2:	8e75                	and	a2,a2,a3
80005fa4:	ce01                	beqz	a2,80005fbc <strnlen+0x86>
80005fa6:	00ff0637          	lui	a2,0xff0
80005faa:	8e75                	and	a2,a2,a3
80005fac:	c205                	beqz	a2,80005fcc <strnlen+0x96>
80005fae:	82e1                	srli	a3,a3,0x18
80005fb0:	00d03633          	snez	a2,a3
80005fb4:	060d                	addi	a2,a2,3 # ff0003 <__DLM_segment_end__+0xdb0003>
80005fb6:	00b67663          	bgeu	a2,a1,80005fc2 <strnlen+0x8c>
80005fba:	a029                	j	80005fc4 <strnlen+0x8e>
80005fbc:	4605                	li	a2,1
80005fbe:	00b66363          	bltu	a2,a1,80005fc4 <strnlen+0x8e>
80005fc2:	862e                	mv	a2,a1
80005fc4:	40a70533          	sub	a0,a4,a0
80005fc8:	9532                	add	a0,a0,a2
80005fca:	8082                	ret
80005fcc:	4609                	li	a2,2
80005fce:	feb67ae3          	bgeu	a2,a1,80005fc2 <strnlen+0x8c>
80005fd2:	bfcd                	j	80005fc4 <strnlen+0x8e>

Disassembly of section .text.libc.__SEGGER_RTL_pow10f:

80005fd4 <__SEGGER_RTL_pow10f>:
80005fd4:	3f8006b7          	lui	a3,0x3f800
80005fd8:	f00687d3          	fmv.w.x	fa5,a3
80005fdc:	20f78553          	fmv.s	fa0,fa5
80005fe0:	c515                	beqz	a0,8000600c <__SEGGER_RTL_pow10f+0x38>
80005fe2:	41f55593          	srai	a1,a0,0x1f
80005fe6:	00b54633          	xor	a2,a0,a1
80005fea:	40b605b3          	sub	a1,a2,a1
80005fee:	80003637          	lui	a2,0x80003
80005ff2:	39060613          	addi	a2,a2,912 # 80003390 <__SEGGER_RTL_aPower2f>
80005ff6:	f0068553          	fmv.w.x	fa0,a3
80005ffa:	0015f693          	andi	a3,a1,1
80005ffe:	c681                	beqz	a3,80006006 <__SEGGER_RTL_pow10f+0x32>
80006000:	6218                	flw	fa4,0(a2)
80006002:	10e57553          	fmul.s	fa0,fa0,fa4
80006006:	8185                	srli	a1,a1,0x1
80006008:	0611                	addi	a2,a2,4
8000600a:	f9e5                	bnez	a1,80005ffa <__SEGGER_RTL_pow10f+0x26>
8000600c:	00055463          	bgez	a0,80006014 <__SEGGER_RTL_pow10f+0x40>
80006010:	18a7f553          	fdiv.s	fa0,fa5,fa0
80006014:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_putc:

80006016 <__SEGGER_RTL_putc>:
80006016:	1141                	addi	sp,sp,-16
80006018:	c606                	sw	ra,12(sp)
8000601a:	c422                	sw	s0,8(sp)
8000601c:	842a                	mv	s0,a0
8000601e:	4908                	lw	a0,16(a0)
80006020:	00b103a3          	sb	a1,7(sp)
80006024:	c11d                	beqz	a0,8000604a <__SEGGER_RTL_putc+0x34>
80006026:	4010                	lw	a2,0(s0)
80006028:	4054                	lw	a3,4(s0)
8000602a:	06d67f63          	bgeu	a2,a3,800060a8 <__SEGGER_RTL_putc+0x92>
8000602e:	4850                	lw	a2,20(s0)
80006030:	00160693          	addi	a3,a2,1
80006034:	9532                	add	a0,a0,a2
80006036:	c854                	sw	a3,20(s0)
80006038:	00b50023          	sb	a1,0(a0)
8000603c:	4848                	lw	a0,20(s0)
8000603e:	4c0c                	lw	a1,24(s0)
80006040:	06b51463          	bne	a0,a1,800060a8 <__SEGGER_RTL_putc+0x92>
80006044:	8522                	mv	a0,s0
80006046:	2885                	jal	800060b6 <__SEGGER_RTL_prin_flush>
80006048:	a085                	j	800060a8 <__SEGGER_RTL_putc+0x92>
8000604a:	4448                	lw	a0,12(s0)
8000604c:	c105                	beqz	a0,8000606c <__SEGGER_RTL_putc+0x56>
8000604e:	4010                	lw	a2,0(s0)
80006050:	4054                	lw	a3,4(s0)
80006052:	04d67b63          	bgeu	a2,a3,800060a8 <__SEGGER_RTL_putc+0x92>
80006056:	00160713          	addi	a4,a2,1
8000605a:	8eb9                	xor	a3,a3,a4
8000605c:	0016b693          	seqz	a3,a3
80006060:	16fd                	addi	a3,a3,-1 # 3f7fffff <_extram_size+0x3d7fffff>
80006062:	8df5                	and	a1,a1,a3
80006064:	9532                	add	a0,a0,a2
80006066:	00b50023          	sb	a1,0(a0)
8000606a:	a83d                	j	800060a8 <__SEGGER_RTL_putc+0x92>
8000606c:	4408                	lw	a0,8(s0)
8000606e:	c115                	beqz	a0,80006092 <__SEGGER_RTL_putc+0x7c>
80006070:	4010                	lw	a2,0(s0)
80006072:	4054                	lw	a3,4(s0)
80006074:	02d67a63          	bgeu	a2,a3,800060a8 <__SEGGER_RTL_putc+0x92>
80006078:	00160713          	addi	a4,a2,1
8000607c:	060a                	slli	a2,a2,0x2
8000607e:	8eb9                	xor	a3,a3,a4
80006080:	0016b693          	seqz	a3,a3
80006084:	16fd                	addi	a3,a3,-1
80006086:	8df5                	and	a1,a1,a3
80006088:	0ff5f593          	zext.b	a1,a1
8000608c:	9532                	add	a0,a0,a2
8000608e:	c10c                	sw	a1,0(a0)
80006090:	a821                	j	800060a8 <__SEGGER_RTL_putc+0x92>
80006092:	5014                	lw	a3,32(s0)
80006094:	ca91                	beqz	a3,800060a8 <__SEGGER_RTL_putc+0x92>
80006096:	4008                	lw	a0,0(s0)
80006098:	404c                	lw	a1,4(s0)
8000609a:	00b57763          	bgeu	a0,a1,800060a8 <__SEGGER_RTL_putc+0x92>
8000609e:	00710593          	addi	a1,sp,7
800060a2:	4605                	li	a2,1
800060a4:	8522                	mv	a0,s0
800060a6:	9682                	jalr	a3
800060a8:	4008                	lw	a0,0(s0)
800060aa:	0505                	addi	a0,a0,1
800060ac:	c008                	sw	a0,0(s0)
800060ae:	40b2                	lw	ra,12(sp)
800060b0:	4422                	lw	s0,8(sp)
800060b2:	0141                	addi	sp,sp,16
800060b4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_prin_flush:

800060b6 <__SEGGER_RTL_prin_flush>:
800060b6:	4950                	lw	a2,20(a0)
800060b8:	ce19                	beqz	a2,800060d6 <__SEGGER_RTL_prin_flush+0x20>
800060ba:	1141                	addi	sp,sp,-16
800060bc:	c606                	sw	ra,12(sp)
800060be:	c422                	sw	s0,8(sp)
800060c0:	842a                	mv	s0,a0
800060c2:	5114                	lw	a3,32(a0)
800060c4:	c681                	beqz	a3,800060cc <__SEGGER_RTL_prin_flush+0x16>
800060c6:	480c                	lw	a1,16(s0)
800060c8:	8522                	mv	a0,s0
800060ca:	9682                	jalr	a3
800060cc:	00042a23          	sw	zero,20(s0)
800060d0:	40b2                	lw	ra,12(sp)
800060d2:	4422                	lw	s0,8(sp)
800060d4:	0141                	addi	sp,sp,16
800060d6:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_print_padding:

800060d8 <__SEGGER_RTL_print_padding>:
800060d8:	02c05963          	blez	a2,8000610a <__SEGGER_RTL_print_padding+0x32>
800060dc:	1101                	addi	sp,sp,-32
800060de:	ce06                	sw	ra,28(sp)
800060e0:	cc22                	sw	s0,24(sp)
800060e2:	ca26                	sw	s1,20(sp)
800060e4:	c84a                	sw	s2,16(sp)
800060e6:	c64e                	sw	s3,12(sp)
800060e8:	892e                	mv	s2,a1
800060ea:	84aa                	mv	s1,a0
800060ec:	00160413          	addi	s0,a2,1
800060f0:	4985                	li	s3,1
800060f2:	8526                	mv	a0,s1
800060f4:	85ca                	mv	a1,s2
800060f6:	3705                	jal	80006016 <__SEGGER_RTL_putc>
800060f8:	147d                	addi	s0,s0,-1
800060fa:	fe89ece3          	bltu	s3,s0,800060f2 <__SEGGER_RTL_print_padding+0x1a>
800060fe:	40f2                	lw	ra,28(sp)
80006100:	4462                	lw	s0,24(sp)
80006102:	44d2                	lw	s1,20(sp)
80006104:	4942                	lw	s2,16(sp)
80006106:	49b2                	lw	s3,12(sp)
80006108:	6105                	addi	sp,sp,32
8000610a:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_pre_padding:

8000610c <__SEGGER_RTL_pre_padding>:
8000610c:	0105f693          	andi	a3,a1,16
80006110:	e699                	bnez	a3,8000611e <__SEGGER_RTL_pre_padding+0x12>
80006112:	2005f593          	andi	a1,a1,512
80006116:	c589                	beqz	a1,80006120 <__SEGGER_RTL_pre_padding+0x14>
80006118:	03000593          	li	a1,48
8000611c:	bf75                	j	800060d8 <__SEGGER_RTL_print_padding>
8000611e:	8082                	ret
80006120:	02000593          	li	a1,32
80006124:	bf55                	j	800060d8 <__SEGGER_RTL_print_padding>

Disassembly of section .text.libc.vfprintf:

80006126 <vfprintf>:
80006126:	1141                	addi	sp,sp,-16
80006128:	c606                	sw	ra,12(sp)
8000612a:	c422                	sw	s0,8(sp)
8000612c:	c226                	sw	s1,4(sp)
8000612e:	c04a                	sw	s2,0(sp)
80006130:	8932                	mv	s2,a2
80006132:	84ae                	mv	s1,a1
80006134:	842a                	mv	s0,a0
80006136:	248040ef          	jal	8000a37e <__SEGGER_RTL_current_locale>
8000613a:	85aa                	mv	a1,a0
8000613c:	8522                	mv	a0,s0
8000613e:	8626                	mv	a2,s1
80006140:	86ca                	mv	a3,s2
80006142:	40b2                	lw	ra,12(sp)
80006144:	4422                	lw	s0,8(sp)
80006146:	4492                	lw	s1,4(sp)
80006148:	4902                	lw	s2,0(sp)
8000614a:	0141                	addi	sp,sp,16
8000614c:	a009                	j	8000614e <vfprintf_l>

Disassembly of section .text.libc.vfprintf_l:

8000614e <vfprintf_l>:
8000614e:	586032ef          	jal	t0,800096d4 <__riscv_save_10>
80006152:	7179                	addi	sp,sp,-48
80006154:	1080                	addi	s0,sp,96
80006156:	8936                	mv	s2,a3
80006158:	89b2                	mv	s3,a2
8000615a:	8a2e                	mv	s4,a1
8000615c:	8aaa                	mv	s5,a0
8000615e:	524030ef          	jal	80009682 <__SEGGER_RTL_X_file_bufsize>
80006162:	8baa                	mv	s7,a0
80006164:	8b0a                	mv	s6,sp
80006166:	053d                	addi	a0,a0,15
80006168:	9941                	andi	a0,a0,-16
8000616a:	40a104b3          	sub	s1,sp,a0
8000616e:	8126                	mv	sp,s1
80006170:	fa840513          	addi	a0,s0,-88
80006174:	02400613          	li	a2,36
80006178:	4581                	li	a1,0
8000617a:	134040ef          	jal	8000a2ae <memset>
8000617e:	80000537          	lui	a0,0x80000
80006182:	800065b7          	lui	a1,0x80006
80006186:	1ba58593          	addi	a1,a1,442 # 800061ba <__SEGGER_RTL_stream_write>
8000618a:	157d                	addi	a0,a0,-1 # 7fffffff <_extram_size+0x7dffffff>
8000618c:	faa42623          	sw	a0,-84(s0)
80006190:	fa942c23          	sw	s1,-72(s0)
80006194:	fd742023          	sw	s7,-64(s0)
80006198:	fd442223          	sw	s4,-60(s0)
8000619c:	fcb42423          	sw	a1,-56(s0)
800061a0:	fd542623          	sw	s5,-52(s0)
800061a4:	fa840513          	addi	a0,s0,-88
800061a8:	85ce                	mv	a1,s3
800061aa:	864a                	mv	a2,s2
800061ac:	2081                	jal	800061ec <__SEGGER_RTL_vfprintf>
800061ae:	815a                	mv	sp,s6
800061b0:	fa040113          	addi	sp,s0,-96
800061b4:	6145                	addi	sp,sp,48
800061b6:	5500306f          	j	80009706 <__riscv_restore_8>

Disassembly of section .text.libc.__SEGGER_RTL_stream_write:

800061ba <__SEGGER_RTL_stream_write>:
800061ba:	5154                	lw	a3,36(a0)
800061bc:	852e                	mv	a0,a1
800061be:	4585                	li	a1,1
800061c0:	60c0306f          	j	800097cc <fwrite>

Disassembly of section .text.libc.printf:

800061c4 <printf>:
800061c4:	7179                	addi	sp,sp,-48
800061c6:	c606                	sw	ra,12(sp)
800061c8:	82aa                	mv	t0,a0
800061ca:	d23e                	sw	a5,36(sp)
800061cc:	d442                	sw	a6,40(sp)
800061ce:	d646                	sw	a7,44(sp)
800061d0:	8c01a503          	lw	a0,-1856(gp) # 12000c0 <stdout>
800061d4:	ca2e                	sw	a1,20(sp)
800061d6:	cc32                	sw	a2,24(sp)
800061d8:	ce36                	sw	a3,28(sp)
800061da:	d03a                	sw	a4,32(sp)
800061dc:	084c                	addi	a1,sp,20
800061de:	c42e                	sw	a1,8(sp)
800061e0:	0850                	addi	a2,sp,20
800061e2:	8596                	mv	a1,t0
800061e4:	3789                	jal	80006126 <vfprintf>
800061e6:	40b2                	lw	ra,12(sp)
800061e8:	6145                	addi	sp,sp,48
800061ea:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_vfprintf_short_float_long:

800061ec <__SEGGER_RTL_vfprintf>:
800061ec:	4e0032ef          	jal	t0,800096cc <__riscv_save_12>
800061f0:	7119                	addi	sp,sp,-128
800061f2:	fea2                	fsw	fs0,124(sp)
800061f4:	fca6                	fsw	fs1,120(sp)
800061f6:	faca                	fsw	fs2,116(sp)
800061f8:	f8ce                	fsw	fs3,112(sp)
800061fa:	f6d2                	fsw	fs4,108(sp)
800061fc:	f4d6                	fsw	fs5,104(sp)
800061fe:	f2da                	fsw	fs6,100(sp)
80006200:	f0de                	fsw	fs7,96(sp)
80006202:	8cae                	mv	s9,a1
80006204:	89aa                	mv	s3,a0
80006206:	448d                	li	s1,3
80006208:	00052023          	sw	zero,0(a0)
8000620c:	4d41                	li	s10,16
8000620e:	05e00c13          	li	s8,94
80006212:	4929                	li	s2,10
80006214:	f00009d3          	fmv.w.x	fs3,zero
80006218:	66666537          	lui	a0,0x66666
8000621c:	800035b7          	lui	a1,0x80003
80006220:	41200437          	lui	s0,0x41200
80006224:	3f8006b7          	lui	a3,0x3f800
80006228:	777d                	lui	a4,0xfffff
8000622a:	555557b7          	lui	a5,0x55555
8000622e:	5045aa07          	flw	fs4,1284(a1) # 80003504 <.Lmerged_single>
80006232:	f0040453          	fmv.w.x	fs0,s0
80006236:	42c805b7          	lui	a1,0x42c80
8000623a:	f0068ad3          	fmv.w.x	fs5,a3
8000623e:	51eb86b7          	lui	a3,0x51eb8
80006242:	f0058b53          	fmv.w.x	fs6,a1
80006246:	3f0005b7          	lui	a1,0x3f000
8000624a:	f0058bd3          	fmv.w.x	fs7,a1
8000624e:	000205b7          	lui	a1,0x20
80006252:	66750513          	addi	a0,a0,1639 # 66666667 <_extram_size+0x64666667>
80006256:	cc2a                	sw	a0,24(sp)
80006258:	7ff70513          	addi	a0,a4,2047 # fffff7ff <__AHB_SRAM_segment_end__+0xfdf77ff>
8000625c:	ca2a                	sw	a0,20(sp)
8000625e:	55678513          	addi	a0,a5,1366 # 55555556 <_extram_size+0x53555556>
80006262:	c42a                	sw	a0,8(sp)
80006264:	51f68513          	addi	a0,a3,1311 # 51eb851f <_extram_size+0x4feb851f>
80006268:	c82a                	sw	a0,16(sp)
8000626a:	02158513          	addi	a0,a1,33 # 20021 <__FLASH_segment_used_size__+0x17fd9>
8000626e:	ce2a                	sw	a0,28(sp)
80006270:	04aa                	slli	s1,s1,0xa
80006272:	d026                	sw	s1,32(sp)
80006274:	84b2                	mv	s1,a2
80006276:	4505                	li	a0,1
80006278:	052e                	slli	a0,a0,0xb
8000627a:	c62a                	sw	a0,12(sp)
8000627c:	80003db7          	lui	s11,0x80003
80006280:	3a8d8d93          	addi	s11,s11,936 # 800033a8 <.LJTI0_0>
80006284:	000cc583          	lbu	a1,0(s9)
80006288:	02500513          	li	a0,37
8000628c:	00a58863          	beq	a1,a0,8000629c <__SEGGER_RTL_vfprintf+0xb0>
80006290:	4e0583e3          	beqz	a1,80006f76 <__SEGGER_RTL_vfprintf+0xd8a>
80006294:	0c85                	addi	s9,s9,1
80006296:	854e                	mv	a0,s3
80006298:	3bbd                	jal	80006016 <__SEGGER_RTL_putc>
8000629a:	b7ed                	j	80006284 <__SEGGER_RTL_vfprintf+0x98>
8000629c:	4b01                	li	s6,0
8000629e:	0c8d                	addi	s9,s9,3
800062a0:	ffecc503          	lbu	a0,-2(s9)
800062a4:	fe050593          	addi	a1,a0,-32
800062a8:	00bd6b63          	bltu	s10,a1,800062be <__SEGGER_RTL_vfprintf+0xd2>
800062ac:	058a                	slli	a1,a1,0x2
800062ae:	95ee                	add	a1,a1,s11
800062b0:	4190                	lw	a2,0(a1)
800062b2:	08000593          	li	a1,128
800062b6:	8602                	jr	a2
800062b8:	04000593          	li	a1,64
800062bc:	a831                	j	800062d8 <__SEGGER_RTL_vfprintf+0xec>
800062be:	03851163          	bne	a0,s8,800062e0 <__SEGGER_RTL_vfprintf+0xf4>
800062c2:	6585                	lui	a1,0x1
800062c4:	a811                	j	800062d8 <__SEGGER_RTL_vfprintf+0xec>
800062c6:	45c1                	li	a1,16
800062c8:	a801                	j	800062d8 <__SEGGER_RTL_vfprintf+0xec>
800062ca:	20000593          	li	a1,512
800062ce:	a029                	j	800062d8 <__SEGGER_RTL_vfprintf+0xec>
800062d0:	65a1                	lui	a1,0x8
800062d2:	a019                	j	800062d8 <__SEGGER_RTL_vfprintf+0xec>
800062d4:	02000593          	li	a1,32
800062d8:	00bb6b33          	or	s6,s6,a1
800062dc:	0c85                	addi	s9,s9,1
800062de:	b7c9                	j	800062a0 <__SEGGER_RTL_vfprintf+0xb4>
800062e0:	fd050593          	addi	a1,a0,-48
800062e4:	0ff5f593          	zext.b	a1,a1
800062e8:	1cfd                	addi	s9,s9,-1
800062ea:	4625                	li	a2,9
800062ec:	04b66263          	bltu	a2,a1,80006330 <__SEGGER_RTL_vfprintf+0x144>
800062f0:	4581                	li	a1,0
800062f2:	0ff57613          	zext.b	a2,a0
800062f6:	000cc503          	lbu	a0,0(s9)
800062fa:	032585b3          	mul	a1,a1,s2
800062fe:	95b2                	add	a1,a1,a2
80006300:	fd058593          	addi	a1,a1,-48 # 7fd0 <__HEAPSIZE__+0x3fd0>
80006304:	fd050613          	addi	a2,a0,-48
80006308:	0ff67613          	zext.b	a2,a2
8000630c:	0c85                	addi	s9,s9,1
8000630e:	ff2662e3          	bltu	a2,s2,800062f2 <__SEGGER_RTL_vfprintf+0x106>
80006312:	a005                	j	80006332 <__SEGGER_RTL_vfprintf+0x146>
80006314:	408c                	lw	a1,0(s1)
80006316:	0491                	addi	s1,s1,4
80006318:	fffcc503          	lbu	a0,-1(s9)
8000631c:	01b5d693          	srli	a3,a1,0x1b
80006320:	8ac1                	andi	a3,a3,16
80006322:	0166eb33          	or	s6,a3,s6
80006326:	41f5d693          	srai	a3,a1,0x1f
8000632a:	8db5                	xor	a1,a1,a3
8000632c:	8d95                	sub	a1,a1,a3
8000632e:	a011                	j	80006332 <__SEGGER_RTL_vfprintf+0x146>
80006330:	4581                	li	a1,0
80006332:	02e00613          	li	a2,46
80006336:	00c51f63          	bne	a0,a2,80006354 <__SEGGER_RTL_vfprintf+0x168>
8000633a:	000cc503          	lbu	a0,0(s9)
8000633e:	02a00613          	li	a2,42
80006342:	00c51b63          	bne	a0,a2,80006358 <__SEGGER_RTL_vfprintf+0x16c>
80006346:	0004aa83          	lw	s5,0(s1)
8000634a:	001cc503          	lbu	a0,1(s9)
8000634e:	0491                	addi	s1,s1,4
80006350:	0c89                	addi	s9,s9,2
80006352:	a825                	j	8000638a <__SEGGER_RTL_vfprintf+0x19e>
80006354:	4a81                	li	s5,0
80006356:	a099                	j	8000639c <__SEGGER_RTL_vfprintf+0x1b0>
80006358:	fd050613          	addi	a2,a0,-48
8000635c:	0ff67613          	zext.b	a2,a2
80006360:	0c85                	addi	s9,s9,1
80006362:	4a81                	li	s5,0
80006364:	46a5                	li	a3,9
80006366:	02c6e963          	bltu	a3,a2,80006398 <__SEGGER_RTL_vfprintf+0x1ac>
8000636a:	0ff57613          	zext.b	a2,a0
8000636e:	000cc503          	lbu	a0,0(s9)
80006372:	032a86b3          	mul	a3,s5,s2
80006376:	9636                	add	a2,a2,a3
80006378:	fd060a93          	addi	s5,a2,-48
8000637c:	fd050613          	addi	a2,a0,-48
80006380:	0ff67613          	zext.b	a2,a2
80006384:	0c85                	addi	s9,s9,1
80006386:	ff2662e3          	bltu	a2,s2,8000636a <__SEGGER_RTL_vfprintf+0x17e>
8000638a:	fffac613          	not	a2,s5
8000638e:	827d                	srli	a2,a2,0x1f
80006390:	0622                	slli	a2,a2,0x8
80006392:	00cb6b33          	or	s6,s6,a2
80006396:	a019                	j	8000639c <__SEGGER_RTL_vfprintf+0x1b0>
80006398:	100b6b13          	ori	s6,s6,256
8000639c:	f9850613          	addi	a2,a0,-104
800063a0:	00761693          	slli	a3,a2,0x7
800063a4:	0662                	slli	a2,a2,0x18
800063a6:	8265                	srli	a2,a2,0x19
800063a8:	8e55                	or	a2,a2,a3
800063aa:	0ff67613          	zext.b	a2,a2
800063ae:	46a5                	li	a3,9
800063b0:	06c6e163          	bltu	a3,a2,80006412 <__SEGGER_RTL_vfprintf+0x226>
800063b4:	060a                	slli	a2,a2,0x2
800063b6:	800036b7          	lui	a3,0x80003
800063ba:	3ec68693          	addi	a3,a3,1004 # 800033ec <.LJTI0_1>
800063be:	9636                	add	a2,a2,a3
800063c0:	4210                	lw	a2,0(a2)
800063c2:	8602                	jr	a2
800063c4:	000cc503          	lbu	a0,0(s9)
800063c8:	0c85                	addi	s9,s9,1
800063ca:	a0a1                	j	80006412 <__SEGGER_RTL_vfprintf+0x226>
800063cc:	000cc503          	lbu	a0,0(s9)
800063d0:	06c00613          	li	a2,108
800063d4:	02c51863          	bne	a0,a2,80006404 <__SEGGER_RTL_vfprintf+0x218>
800063d8:	001cc503          	lbu	a0,1(s9)
800063dc:	0c89                	addi	s9,s9,2
800063de:	a005                	j	800063fe <__SEGGER_RTL_vfprintf+0x212>
800063e0:	000cc503          	lbu	a0,0(s9)
800063e4:	06800613          	li	a2,104
800063e8:	02c51263          	bne	a0,a2,8000640c <__SEGGER_RTL_vfprintf+0x220>
800063ec:	001cc503          	lbu	a0,1(s9)
800063f0:	0c89                	addi	s9,s9,2
800063f2:	008b6b13          	ori	s6,s6,8
800063f6:	a831                	j	80006412 <__SEGGER_RTL_vfprintf+0x226>
800063f8:	000cc503          	lbu	a0,0(s9)
800063fc:	0c85                	addi	s9,s9,1
800063fe:	002b6b13          	ori	s6,s6,2
80006402:	a801                	j	80006412 <__SEGGER_RTL_vfprintf+0x226>
80006404:	0c85                	addi	s9,s9,1
80006406:	001b6b13          	ori	s6,s6,1
8000640a:	a021                	j	80006412 <__SEGGER_RTL_vfprintf+0x226>
8000640c:	0c85                	addi	s9,s9,1
8000640e:	004b6b13          	ori	s6,s6,4
80006412:	00b02633          	sgtz	a2,a1
80006416:	40c00633          	neg	a2,a2
8000641a:	00b67bb3          	and	s7,a2,a1
8000641e:	04600593          	li	a1,70
80006422:	02a5d463          	bge	a1,a0,8000644a <__SEGGER_RTL_vfprintf+0x25e>
80006426:	f9d50593          	addi	a1,a0,-99
8000642a:	4655                	li	a2,21
8000642c:	04b66a63          	bltu	a2,a1,80006480 <__SEGGER_RTL_vfprintf+0x294>
80006430:	058a                	slli	a1,a1,0x2
80006432:	80003637          	lui	a2,0x80003
80006436:	41460613          	addi	a2,a2,1044 # 80003414 <.LJTI0_2>
8000643a:	95b2                	add	a1,a1,a2
8000643c:	418c                	lw	a1,0(a1)
8000643e:	8582                	jr	a1
80006440:	d402                	sw	zero,40(sp)
80006442:	6591                	lui	a1,0x4
80006444:	00bb6a33          	or	s4,s6,a1
80006448:	a231                	j	80006554 <__SEGGER_RTL_vfprintf+0x368>
8000644a:	04400593          	li	a1,68
8000644e:	02a5d263          	bge	a1,a0,80006472 <__SEGGER_RTL_vfprintf+0x286>
80006452:	04500593          	li	a1,69
80006456:	04b50863          	beq	a0,a1,800064a6 <__SEGGER_RTL_vfprintf+0x2ba>
8000645a:	04600593          	li	a1,70
8000645e:	e2b513e3          	bne	a0,a1,80006284 <__SEGGER_RTL_vfprintf+0x98>
80006462:	6509                	lui	a0,0x2
80006464:	00ab6b33          	or	s6,s6,a0
80006468:	85a6                	mv	a1,s1
8000646a:	5502                	lw	a0,32(sp)
8000646c:	c0050513          	addi	a0,a0,-1024 # 1c00 <__NOR_CFG_OPTION_segment_size__+0x1000>
80006470:	accd                	j	80006762 <__SEGGER_RTL_vfprintf+0x576>
80006472:	02500593          	li	a1,37
80006476:	5ab51263          	bne	a0,a1,80006a1a <__SEGGER_RTL_vfprintf+0x82e>
8000647a:	02500593          	li	a1,37
8000647e:	bd21                	j	80006296 <__SEGGER_RTL_vfprintf+0xaa>
80006480:	04700593          	li	a1,71
80006484:	2cb50a63          	beq	a0,a1,80006758 <__SEGGER_RTL_vfprintf+0x56c>
80006488:	05800593          	li	a1,88
8000648c:	deb51ce3          	bne	a0,a1,80006284 <__SEGGER_RTL_vfprintf+0x98>
80006490:	6589                	lui	a1,0x2
80006492:	00bb6b33          	or	s6,s6,a1
80006496:	07800593          	li	a1,120
8000649a:	08b50f63          	beq	a0,a1,80006538 <__SEGGER_RTL_vfprintf+0x34c>
8000649e:	658d                	lui	a1,0x3
800064a0:	05858593          	addi	a1,a1,88 # 3058 <__BOOT_HEADER_segment_size__+0x1058>
800064a4:	a869                	j	8000653e <__SEGGER_RTL_vfprintf+0x352>
800064a6:	6509                	lui	a0,0x2
800064a8:	00ab6b33          	or	s6,s6,a0
800064ac:	85a6                	mv	a1,s1
800064ae:	400b6493          	ori	s1,s6,1024
800064b2:	ac55                	j	80006766 <__SEGGER_RTL_vfprintf+0x57a>
800064b4:	100b7593          	andi	a1,s6,256
800064b8:	c199                	beqz	a1,800064be <__SEGGER_RTL_vfprintf+0x2d2>
800064ba:	dffb7b13          	andi	s6,s6,-513
800064be:	d402                	sw	zero,40(sp)
800064c0:	8a5a                	mv	s4,s6
800064c2:	a849                	j	80006554 <__SEGGER_RTL_vfprintf+0x368>
800064c4:	d25e                	sw	s7,36(sp)
800064c6:	4b81                	li	s7,0
800064c8:	0004ac03          	lw	s8,0(s1)
800064cc:	0491                	addi	s1,s1,4
800064ce:	018b1593          	slli	a1,s6,0x18
800064d2:	85fd                	srai	a1,a1,0x1f
800064d4:	0235f593          	andi	a1,a1,35
800064d8:	d42e                	sw	a1,40(sp)
800064da:	100b6a13          	ori	s4,s6,256
800064de:	4aa1                	li	s5,8
800064e0:	ac31                	j	800066fc <__SEGGER_RTL_vfprintf+0x510>
800064e2:	8aa6                	mv	s5,s1
800064e4:	0004c483          	lbu	s1,0(s1)
800064e8:	0a91                	addi	s5,s5,4
800064ea:	fffb8a13          	addi	s4,s7,-1
800064ee:	854e                	mv	a0,s3
800064f0:	85da                	mv	a1,s6
800064f2:	8652                	mv	a2,s4
800064f4:	3921                	jal	8000610c <__SEGGER_RTL_pre_padding>
800064f6:	854e                	mv	a0,s3
800064f8:	85a6                	mv	a1,s1
800064fa:	3e31                	jal	80006016 <__SEGGER_RTL_putc>
800064fc:	84d6                	mv	s1,s5
800064fe:	a659                	j	80006884 <__SEGGER_RTL_vfprintf+0x698>
80006500:	4088                	lw	a0,0(s1)
80006502:	008b7593          	andi	a1,s6,8
80006506:	50059d63          	bnez	a1,80006a20 <__SEGGER_RTL_vfprintf+0x834>
8000650a:	0009a583          	lw	a1,0(s3)
8000650e:	002b7413          	andi	s0,s6,2
80006512:	54041e63          	bnez	s0,80006a6e <__SEGGER_RTL_vfprintf+0x882>
80006516:	c10c                	sw	a1,0(a0)
80006518:	abb1                	j	80006a74 <__SEGGER_RTL_vfprintf+0x888>
8000651a:	4088                	lw	a0,0(s1)
8000651c:	0491                	addi	s1,s1,4
8000651e:	ae11                	j	80006832 <__SEGGER_RTL_vfprintf+0x646>
80006520:	100b7593          	andi	a1,s6,256
80006524:	8a5a                	mv	s4,s6
80006526:	c199                	beqz	a1,8000652c <__SEGGER_RTL_vfprintf+0x340>
80006528:	dffb7a13          	andi	s4,s6,-513
8000652c:	0b62                	slli	s6,s6,0x18
8000652e:	405b5593          	srai	a1,s6,0x5
80006532:	81f9                	srli	a1,a1,0x1e
80006534:	0592                	slli	a1,a1,0x4
80006536:	a831                	j	80006552 <__SEGGER_RTL_vfprintf+0x366>
80006538:	658d                	lui	a1,0x3
8000653a:	07858593          	addi	a1,a1,120 # 3078 <__BOOT_HEADER_segment_size__+0x1078>
8000653e:	100b7613          	andi	a2,s6,256
80006542:	8a5a                	mv	s4,s6
80006544:	c219                	beqz	a2,8000654a <__SEGGER_RTL_vfprintf+0x35e>
80006546:	dffb7a13          	andi	s4,s6,-513
8000654a:	0b62                	slli	s6,s6,0x18
8000654c:	41fb5613          	srai	a2,s6,0x1f
80006550:	8df1                	and	a1,a1,a2
80006552:	d42e                	sw	a1,40(sp)
80006554:	002a7613          	andi	a2,s4,2
80006558:	011a1693          	slli	a3,s4,0x11
8000655c:	004a7593          	andi	a1,s4,4
80006560:	d25e                	sw	s7,36(sp)
80006562:	0006c663          	bltz	a3,8000656e <__SEGGER_RTL_vfprintf+0x382>
80006566:	e20d                	bnez	a2,80006588 <__SEGGER_RTL_vfprintf+0x39c>
80006568:	00448693          	addi	a3,s1,4
8000656c:	a02d                	j	80006596 <__SEGGER_RTL_vfprintf+0x3aa>
8000656e:	e229                	bnez	a2,800065b0 <__SEGGER_RTL_vfprintf+0x3c4>
80006570:	0004ac03          	lw	s8,0(s1)
80006574:	00448693          	addi	a3,s1,4
80006578:	41fc5b93          	srai	s7,s8,0x1f
8000657c:	c5a1                	beqz	a1,800065c4 <__SEGGER_RTL_vfprintf+0x3d8>
8000657e:	010c1593          	slli	a1,s8,0x10
80006582:	4105dc13          	srai	s8,a1,0x10
80006586:	a0b1                	j	800065d2 <__SEGGER_RTL_vfprintf+0x3e6>
80006588:	00748613          	addi	a2,s1,7
8000658c:	ff867493          	andi	s1,a2,-8
80006590:	40d0                	lw	a2,4(s1)
80006592:	00848693          	addi	a3,s1,8
80006596:	0004ac03          	lw	s8,0(s1)
8000659a:	e9a9                	bnez	a1,800065ec <__SEGGER_RTL_vfprintf+0x400>
8000659c:	008a7593          	andi	a1,s4,8
800065a0:	c199                	beqz	a1,800065a6 <__SEGGER_RTL_vfprintf+0x3ba>
800065a2:	0ffc7c13          	zext.b	s8,s8
800065a6:	818d                	srli	a1,a1,0x3
800065a8:	15fd                	addi	a1,a1,-1
800065aa:	00c5fbb3          	and	s7,a1,a2
800065ae:	a095                	j	80006612 <__SEGGER_RTL_vfprintf+0x426>
800065b0:	00748613          	addi	a2,s1,7
800065b4:	9a61                	andi	a2,a2,-8
800065b6:	00062c03          	lw	s8,0(a2)
800065ba:	00462b83          	lw	s7,4(a2)
800065be:	00860693          	addi	a3,a2,8
800065c2:	fdd5                	bnez	a1,8000657e <__SEGGER_RTL_vfprintf+0x392>
800065c4:	008a7593          	andi	a1,s4,8
800065c8:	c599                	beqz	a1,800065d6 <__SEGGER_RTL_vfprintf+0x3ea>
800065ca:	018c1593          	slli	a1,s8,0x18
800065ce:	4185dc13          	srai	s8,a1,0x18
800065d2:	41f5db93          	srai	s7,a1,0x1f
800065d6:	020bc063          	bltz	s7,800065f6 <__SEGGER_RTL_vfprintf+0x40a>
800065da:	020a7593          	andi	a1,s4,32
800065de:	e59d                	bnez	a1,8000660c <__SEGGER_RTL_vfprintf+0x420>
800065e0:	040a7593          	andi	a1,s4,64
800065e4:	c59d                	beqz	a1,80006612 <__SEGGER_RTL_vfprintf+0x426>
800065e6:	02000593          	li	a1,32
800065ea:	a01d                	j	80006610 <__SEGGER_RTL_vfprintf+0x424>
800065ec:	4b81                	li	s7,0
800065ee:	0c42                	slli	s8,s8,0x10
800065f0:	010c5c13          	srli	s8,s8,0x10
800065f4:	a839                	j	80006612 <__SEGGER_RTL_vfprintf+0x426>
800065f6:	018035b3          	snez	a1,s8
800065fa:	41800c33          	neg	s8,s8
800065fe:	41700633          	neg	a2,s7
80006602:	40b60bb3          	sub	s7,a2,a1
80006606:	02d00593          	li	a1,45
8000660a:	a019                	j	80006610 <__SEGGER_RTL_vfprintf+0x424>
8000660c:	02b00593          	li	a1,43
80006610:	d42e                	sw	a1,40(sp)
80006612:	100a7593          	andi	a1,s4,256
80006616:	c199                	beqz	a1,8000661c <__SEGGER_RTL_vfprintf+0x430>
80006618:	dffa7a13          	andi	s4,s4,-513
8000661c:	100a7593          	andi	a1,s4,256
80006620:	e191                	bnez	a1,80006624 <__SEGGER_RTL_vfprintf+0x438>
80006622:	4a85                	li	s5,1
80006624:	f9c50593          	addi	a1,a0,-100 # 1f9c <__NOR_CFG_OPTION_segment_size__+0x139c>
80006628:	4651                	li	a2,20
8000662a:	0cb66463          	bltu	a2,a1,800066f2 <__SEGGER_RTL_vfprintf+0x506>
8000662e:	4672                	lw	a2,28(sp)
80006630:	00b65633          	srl	a2,a2,a1
80006634:	8a05                	andi	a2,a2,1
80006636:	ea31                	bnez	a2,8000668a <__SEGGER_RTL_vfprintf+0x49e>
80006638:	00101637          	lui	a2,0x101
8000663c:	00b65633          	srl	a2,a2,a1
80006640:	8a05                	andi	a2,a2,1
80006642:	ee45                	bnez	a2,800066fa <__SEGGER_RTL_vfprintf+0x50e>
80006644:	462d                	li	a2,11
80006646:	0ac59663          	bne	a1,a2,800066f2 <__SEGGER_RTL_vfprintf+0x506>
8000664a:	8736                	mv	a4,a3
8000664c:	4b01                	li	s6,0
8000664e:	017c6533          	or	a0,s8,s7
80006652:	c915                	beqz	a0,80006686 <__SEGGER_RTL_vfprintf+0x49a>
80006654:	003c5513          	srli	a0,s8,0x3
80006658:	01db9593          	slli	a1,s7,0x1d
8000665c:	8dc9                	or	a1,a1,a0
8000665e:	04610513          	addi	a0,sp,70
80006662:	007c7613          	andi	a2,s8,7
80006666:	8c2e                	mv	s8,a1
80006668:	0b05                	addi	s6,s6,1
8000666a:	003bdb93          	srli	s7,s7,0x3
8000666e:	818d                	srli	a1,a1,0x3
80006670:	03060613          	addi	a2,a2,48 # 101030 <__AXI_SRAM_segment_size__+0x81030>
80006674:	017c66b3          	or	a3,s8,s7
80006678:	00c50023          	sb	a2,0(a0)
8000667c:	01db9613          	slli	a2,s7,0x1d
80006680:	8dd1                	or	a1,a1,a2
80006682:	0505                	addi	a0,a0,1
80006684:	fef9                	bnez	a3,80006662 <__SEGGER_RTL_vfprintf+0x476>
80006686:	d63a                	sw	a4,44(sp)
80006688:	acb5                	j	80006904 <__SEGGER_RTL_vfprintf+0x718>
8000668a:	d636                	sw	a3,44(sp)
8000668c:	017c6533          	or	a0,s8,s7
80006690:	c171                	beqz	a0,80006754 <__SEGGER_RTL_vfprintf+0x568>
80006692:	4b01                	li	s6,0
80006694:	6521                	lui	a0,0x8
80006696:	00aa74b3          	and	s1,s4,a0
8000669a:	c085                	beqz	s1,800066ba <__SEGGER_RTL_vfprintf+0x4ce>
8000669c:	003b7513          	andi	a0,s6,3
800066a0:	458d                	li	a1,3
800066a2:	00b51c63          	bne	a0,a1,800066ba <__SEGGER_RTL_vfprintf+0x4ce>
800066a6:	04610413          	addi	s0,sp,70
800066aa:	01640533          	add	a0,s0,s6
800066ae:	02c00593          	li	a1,44
800066b2:	00b50023          	sb	a1,0(a0) # 8000 <__AHB_SRAM_segment_size__>
800066b6:	0b05                	addi	s6,s6,1
800066b8:	a019                	j	800066be <__SEGGER_RTL_vfprintf+0x4d2>
800066ba:	04610413          	addi	s0,sp,70
800066be:	4629                	li	a2,10
800066c0:	8562                	mv	a0,s8
800066c2:	85de                	mv	a1,s7
800066c4:	4681                	li	a3,0
800066c6:	2fc030ef          	jal	800099c2 <__udivdi3>
800066ca:	001bb613          	seqz	a2,s7
800066ce:	032506b3          	mul	a3,a0,s2
800066d2:	01640733          	add	a4,s0,s6
800066d6:	40dc06b3          	sub	a3,s8,a3
800066da:	00ac3793          	sltiu	a5,s8,10
800066de:	8e7d                	and	a2,a2,a5
800066e0:	0306e693          	ori	a3,a3,48
800066e4:	00d70023          	sb	a3,0(a4)
800066e8:	0b05                	addi	s6,s6,1
800066ea:	8c2a                	mv	s8,a0
800066ec:	8bae                	mv	s7,a1
800066ee:	d655                	beqz	a2,8000669a <__SEGGER_RTL_vfprintf+0x4ae>
800066f0:	ac11                	j	80006904 <__SEGGER_RTL_vfprintf+0x718>
800066f2:	05800593          	li	a1,88
800066f6:	20b51563          	bne	a0,a1,80006900 <__SEGGER_RTL_vfprintf+0x714>
800066fa:	84b6                	mv	s1,a3
800066fc:	017c6533          	or	a0,s8,s7
80006700:	d626                	sw	s1,44(sp)
80006702:	c929                	beqz	a0,80006754 <__SEGGER_RTL_vfprintf+0x568>
80006704:	012a1593          	slli	a1,s4,0x12
80006708:	8000a537          	lui	a0,0x8000a
8000670c:	58450513          	addi	a0,a0,1412 # 8000a584 <__SEGGER_RTL_hex_lc>
80006710:	0005d663          	bgez	a1,8000671c <__SEGGER_RTL_vfprintf+0x530>
80006714:	8000a537          	lui	a0,0x8000a
80006718:	57450513          	addi	a0,a0,1396 # 8000a574 <__SEGGER_RTL_hex_uc>
8000671c:	4b01                	li	s6,0
8000671e:	004c5593          	srli	a1,s8,0x4
80006722:	01cb9613          	slli	a2,s7,0x1c
80006726:	8e4d                	or	a2,a2,a1
80006728:	04610593          	addi	a1,sp,70
8000672c:	00fc7693          	andi	a3,s8,15
80006730:	8c32                	mv	s8,a2
80006732:	004bdb93          	srli	s7,s7,0x4
80006736:	8211                	srli	a2,a2,0x4
80006738:	96aa                	add	a3,a3,a0
8000673a:	017c6733          	or	a4,s8,s7
8000673e:	0006c683          	lbu	a3,0(a3)
80006742:	01cb9793          	slli	a5,s7,0x1c
80006746:	8e5d                	or	a2,a2,a5
80006748:	0b05                	addi	s6,s6,1
8000674a:	00d58023          	sb	a3,0(a1)
8000674e:	0585                	addi	a1,a1,1
80006750:	ff71                	bnez	a4,8000672c <__SEGGER_RTL_vfprintf+0x540>
80006752:	aa4d                	j	80006904 <__SEGGER_RTL_vfprintf+0x718>
80006754:	4b01                	li	s6,0
80006756:	a27d                	j	80006904 <__SEGGER_RTL_vfprintf+0x718>
80006758:	6509                	lui	a0,0x2
8000675a:	00ab6b33          	or	s6,s6,a0
8000675e:	85a6                	mv	a1,s1
80006760:	5502                	lw	a0,32(sp)
80006762:	00ab64b3          	or	s1,s6,a0
80006766:	0024f513          	andi	a0,s1,2
8000676a:	ed11                	bnez	a0,80006786 <__SEGGER_RTL_vfprintf+0x59a>
8000676c:	00758513          	addi	a0,a1,7
80006770:	ff857613          	andi	a2,a0,-8
80006774:	4208                	lw	a0,0(a2)
80006776:	424c                	lw	a1,4(a2)
80006778:	0621                	addi	a2,a2,8
8000677a:	d632                	sw	a2,44(sp)
8000677c:	cfaff0ef          	jal	80005c76 <__truncdfsf2>
80006780:	20a504d3          	fmv.s	fs1,fa0
80006784:	a015                	j	800067a8 <__SEGGER_RTL_vfprintf+0x5bc>
80006786:	842e                	mv	s0,a1
80006788:	4188                	lw	a0,0(a1)
8000678a:	410c                	lw	a1,0(a0)
8000678c:	4150                	lw	a2,4(a0)
8000678e:	4514                	lw	a3,8(a0)
80006790:	4558                	lw	a4,12(a0)
80006792:	0411                	addi	s0,s0,4 # 41200004 <_extram_size+0x3f200004>
80006794:	1808                	addi	a0,sp,48
80006796:	d82e                	sw	a1,48(sp)
80006798:	da32                	sw	a2,52(sp)
8000679a:	dc36                	sw	a3,56(sp)
8000679c:	de3a                	sw	a4,60(sp)
8000679e:	13e030ef          	jal	800098dc <__trunctfsf2>
800067a2:	20a504d3          	fmv.s	fs1,fa0
800067a6:	d622                	sw	s0,44(sp)
800067a8:	1004f513          	andi	a0,s1,256
800067ac:	e111                	bnez	a0,800067b0 <__SEGGER_RTL_vfprintf+0x5c4>
800067ae:	4a99                	li	s5,6
800067b0:	000a9863          	bnez	s5,800067c0 <__SEGGER_RTL_vfprintf+0x5d4>
800067b4:	5582                	lw	a1,32(sp)
800067b6:	00b4f533          	and	a0,s1,a1
800067ba:	8d2d                	xor	a0,a0,a1
800067bc:	00153a93          	seqz	s5,a0
800067c0:	20948553          	fmv.s	fa0,fs1
800067c4:	d52ff0ef          	jal	80005d16 <__SEGGER_RTL_float32_isinf>
800067c8:	c105                	beqz	a0,800067e8 <__SEGGER_RTL_vfprintf+0x5fc>
800067ca:	a1349553          	flt.s	a0,fs1,fs3
800067ce:	6589                	lui	a1,0x2
800067d0:	8de5                	and	a1,a1,s1
800067d2:	cd0d                	beqz	a0,8000680c <__SEGGER_RTL_vfprintf+0x620>
800067d4:	8000a537          	lui	a0,0x8000a
800067d8:	4e150513          	addi	a0,a0,1249 # 8000a4e1 <.L.str.2>
800067dc:	c9a1                	beqz	a1,8000682c <__SEGGER_RTL_vfprintf+0x640>
800067de:	80004537          	lui	a0,0x80004
800067e2:	a3b50513          	addi	a0,a0,-1477 # 80003a3b <.L.str.1>
800067e6:	a099                	j	8000682c <__SEGGER_RTL_vfprintf+0x640>
800067e8:	20948553          	fmv.s	fa0,fs1
800067ec:	d20ff0ef          	jal	80005d0c <__SEGGER_RTL_float32_isnan>
800067f0:	c545                	beqz	a0,80006898 <__SEGGER_RTL_vfprintf+0x6ac>
800067f2:	01249593          	slli	a1,s1,0x12
800067f6:	8000a537          	lui	a0,0x8000a
800067fa:	59850513          	addi	a0,a0,1432 # 8000a598 <.L.str.6>
800067fe:	0205d763          	bgez	a1,8000682c <__SEGGER_RTL_vfprintf+0x640>
80006802:	8000a537          	lui	a0,0x8000a
80006806:	59450513          	addi	a0,a0,1428 # 8000a594 <.L.str.5>
8000680a:	a00d                	j	8000682c <__SEGGER_RTL_vfprintf+0x640>
8000680c:	c591                	beqz	a1,80006818 <__SEGGER_RTL_vfprintf+0x62c>
8000680e:	8000a5b7          	lui	a1,0x8000a
80006812:	4e658593          	addi	a1,a1,1254 # 8000a4e6 <.L.str.3>
80006816:	a029                	j	80006820 <__SEGGER_RTL_vfprintf+0x634>
80006818:	8000a5b7          	lui	a1,0x8000a
8000681c:	4eb58593          	addi	a1,a1,1259 # 8000a4eb <.L.str.4>
80006820:	00158513          	addi	a0,a1,1
80006824:	0204f613          	andi	a2,s1,32
80006828:	c211                	beqz	a2,8000682c <__SEGGER_RTL_vfprintf+0x640>
8000682a:	852e                	mv	a0,a1
8000682c:	eff4fb13          	andi	s6,s1,-257
80006830:	54b2                	lw	s1,44(sp)
80006832:	80004437          	lui	s0,0x80004
80006836:	aa540413          	addi	s0,s0,-1371 # 80003aa5 <.L.str>
8000683a:	c111                	beqz	a0,8000683e <__SEGGER_RTL_vfprintf+0x652>
8000683c:	842a                	mv	s0,a0
8000683e:	100b7513          	andi	a0,s6,256
80006842:	e509                	bnez	a0,8000684c <__SEGGER_RTL_vfprintf+0x660>
80006844:	8522                	mv	a0,s0
80006846:	2d1030ef          	jal	8000a316 <strlen>
8000684a:	a029                	j	80006854 <__SEGGER_RTL_vfprintf+0x668>
8000684c:	8522                	mv	a0,s0
8000684e:	85d6                	mv	a1,s5
80006850:	ee6ff0ef          	jal	80005f36 <strnlen>
80006854:	8aaa                	mv	s5,a0
80006856:	dffb7b13          	andi	s6,s6,-513
8000685a:	40ab8a33          	sub	s4,s7,a0
8000685e:	854e                	mv	a0,s3
80006860:	85da                	mv	a1,s6
80006862:	8652                	mv	a2,s4
80006864:	3065                	jal	8000610c <__SEGGER_RTL_pre_padding>
80006866:	000a8f63          	beqz	s5,80006884 <__SEGGER_RTL_vfprintf+0x698>
8000686a:	8ba6                	mv	s7,s1
8000686c:	9aa2                	add	s5,s5,s0
8000686e:	00044583          	lbu	a1,0(s0)
80006872:	00140493          	addi	s1,s0,1
80006876:	854e                	mv	a0,s3
80006878:	f9eff0ef          	jal	80006016 <__SEGGER_RTL_putc>
8000687c:	8426                	mv	s0,s1
8000687e:	ff5498e3          	bne	s1,s5,8000686e <__SEGGER_RTL_vfprintf+0x682>
80006882:	84de                	mv	s1,s7
80006884:	010b7413          	andi	s0,s6,16
80006888:	9e040ee3          	beqz	s0,80006284 <__SEGGER_RTL_vfprintf+0x98>
8000688c:	02000593          	li	a1,32
80006890:	854e                	mv	a0,s3
80006892:	8652                	mv	a2,s4
80006894:	3091                	jal	800060d8 <__SEGGER_RTL_print_padding>
80006896:	b2fd                	j	80006284 <__SEGGER_RTL_vfprintf+0x98>
80006898:	20948553          	fmv.s	fa0,fs1
8000689c:	c84ff0ef          	jal	80005d20 <__SEGGER_RTL_float32_isnormal>
800068a0:	21398953          	fmv.s	fs2,fs3
800068a4:	c119                	beqz	a0,800068aa <__SEGGER_RTL_vfprintf+0x6be>
800068a6:	20948953          	fmv.s	fs2,fs1
800068aa:	21290553          	fmv.s	fa0,fs2
800068ae:	048030ef          	jal	800098f6 <__SEGGER_RTL_float32_signbit>
800068b2:	842a                	mv	s0,a0
800068b4:	212904d3          	fmv.s	fs1,fs2
800068b8:	c119                	beqz	a0,800068be <__SEGGER_RTL_vfprintf+0x6d2>
800068ba:	212914d3          	fneg.s	fs1,fs2
800068be:	08e8                	addi	a0,sp,92
800068c0:	20948553          	fmv.s	fa0,fs1
800068c4:	c66ff0ef          	jal	80005d2a <frexpf>
800068c8:	4576                	lw	a0,92(sp)
800068ca:	00151593          	slli	a1,a0,0x1
800068ce:	952e                	add	a0,a0,a1
800068d0:	45e2                	lw	a1,24(sp)
800068d2:	02b51533          	mulh	a0,a0,a1
800068d6:	01f55593          	srli	a1,a0,0x1f
800068da:	8509                	srai	a0,a0,0x2
800068dc:	952e                	add	a0,a0,a1
800068de:	a13925d3          	feq.s	a1,fs2,fs3
800068e2:	ceaa                	sw	a0,92(sp)
800068e4:	0e059163          	bnez	a1,800069c6 <__SEGGER_RTL_vfprintf+0x7da>
800068e8:	0505                	addi	a0,a0,1
800068ea:	eeaff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
800068ee:	a0951553          	flt.s	a0,fa0,fs1
800068f2:	c161                	beqz	a0,800069b2 <__SEGGER_RTL_vfprintf+0x7c6>
800068f4:	4576                	lw	a0,92(sp)
800068f6:	00150593          	addi	a1,a0,1
800068fa:	ceae                	sw	a1,92(sp)
800068fc:	0509                	addi	a0,a0,2
800068fe:	b7f5                	j	800068ea <__SEGGER_RTL_vfprintf+0x6fe>
80006900:	4b01                	li	s6,0
80006902:	d636                	sw	a3,44(sp)
80006904:	416a8533          	sub	a0,s5,s6
80006908:	5ba2                	lw	s7,40(sp)
8000690a:	100bb593          	sltiu	a1,s7,256
8000690e:	001bb613          	seqz	a2,s7
80006912:	15f9                	addi	a1,a1,-2
80006914:	167d                	addi	a2,a2,-1
80006916:	8df1                	and	a1,a1,a2
80006918:	00a02633          	sgtz	a2,a0
8000691c:	40c004b3          	neg	s1,a2
80006920:	8ce9                	and	s1,s1,a0
80006922:	009b0533          	add	a0,s6,s1
80006926:	5412                	lw	s0,36(sp)
80006928:	8c09                	sub	s0,s0,a0
8000692a:	200a7513          	andi	a0,s4,512
8000692e:	00b40ab3          	add	s5,s0,a1
80006932:	05e00c13          	li	s8,94
80006936:	e519                	bnez	a0,80006944 <__SEGGER_RTL_vfprintf+0x758>
80006938:	854e                	mv	a0,s3
8000693a:	85d2                	mv	a1,s4
8000693c:	8656                	mv	a2,s5
8000693e:	fceff0ef          	jal	8000610c <__SEGGER_RTL_pre_padding>
80006942:	4a81                	li	s5,0
80006944:	04510413          	addi	s0,sp,69
80006948:	10000513          	li	a0,256
8000694c:	00abe863          	bltu	s7,a0,8000695c <__SEGGER_RTL_vfprintf+0x770>
80006950:	008bd593          	srli	a1,s7,0x8
80006954:	854e                	mv	a0,s3
80006956:	ec0ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
8000695a:	a019                	j	80006960 <__SEGGER_RTL_vfprintf+0x774>
8000695c:	000b8663          	beqz	s7,80006968 <__SEGGER_RTL_vfprintf+0x77c>
80006960:	854e                	mv	a0,s3
80006962:	85de                	mv	a1,s7
80006964:	eb2ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006968:	854e                	mv	a0,s3
8000696a:	85d2                	mv	a1,s4
8000696c:	8656                	mv	a2,s5
8000696e:	f9eff0ef          	jal	8000610c <__SEGGER_RTL_pre_padding>
80006972:	03000593          	li	a1,48
80006976:	854e                	mv	a0,s3
80006978:	8626                	mv	a2,s1
8000697a:	f5eff0ef          	jal	800060d8 <__SEGGER_RTL_print_padding>
8000697e:	4b85                	li	s7,1
80006980:	01605d63          	blez	s6,8000699a <__SEGGER_RTL_vfprintf+0x7ae>
80006984:	84da                	mv	s1,s6
80006986:	01640533          	add	a0,s0,s6
8000698a:	00054583          	lbu	a1,0(a0)
8000698e:	1b7d                	addi	s6,s6,-1
80006990:	854e                	mv	a0,s3
80006992:	e84ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006996:	fe9be7e3          	bltu	s7,s1,80006984 <__SEGGER_RTL_vfprintf+0x798>
8000699a:	010a7513          	andi	a0,s4,16
8000699e:	54b2                	lw	s1,44(sp)
800069a0:	8e0502e3          	beqz	a0,80006284 <__SEGGER_RTL_vfprintf+0x98>
800069a4:	02000593          	li	a1,32
800069a8:	854e                	mv	a0,s3
800069aa:	8656                	mv	a2,s5
800069ac:	f2cff0ef          	jal	800060d8 <__SEGGER_RTL_print_padding>
800069b0:	b8d1                	j	80006284 <__SEGGER_RTL_vfprintf+0x98>
800069b2:	4576                	lw	a0,92(sp)
800069b4:	e20ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
800069b8:	a0a49553          	flt.s	a0,fs1,fa0
800069bc:	c509                	beqz	a0,800069c6 <__SEGGER_RTL_vfprintf+0x7da>
800069be:	4576                	lw	a0,92(sp)
800069c0:	157d                	addi	a0,a0,-1
800069c2:	ceaa                	sw	a0,92(sp)
800069c4:	bfc5                	j	800069b4 <__SEGGER_RTL_vfprintf+0x7c8>
800069c6:	00143513          	seqz	a0,s0
800069ca:	157d                	addi	a0,a0,-1
800069cc:	06057593          	andi	a1,a0,96
800069d0:	4576                	lw	a0,92(sp)
800069d2:	00b4eb33          	or	s6,s1,a1
800069d6:	5582                	lw	a1,32(sp)
800069d8:	00bb7433          	and	s0,s6,a1
800069dc:	40000593          	li	a1,1024
800069e0:	02b40563          	beq	s0,a1,80006a0a <__SEGGER_RTL_vfprintf+0x81e>
800069e4:	5582                	lw	a1,32(sp)
800069e6:	00b41763          	bne	s0,a1,800069f4 <__SEGGER_RTL_vfprintf+0x808>
800069ea:	03555063          	bge	a0,s5,80006a0a <__SEGGER_RTL_vfprintf+0x81e>
800069ee:	55ed                	li	a1,-5
800069f0:	00a5dd63          	bge	a1,a0,80006a0a <__SEGGER_RTL_vfprintf+0x81e>
800069f4:	400b7593          	andi	a1,s6,1024
800069f8:	080b7693          	andi	a3,s6,128
800069fc:	d436                	sw	a3,40(sp)
800069fe:	cdc5                	beqz	a1,80006ab6 <__SEGGER_RTL_vfprintf+0x8ca>
80006a00:	45b9                	li	a1,14
80006a02:	06a5dc63          	bge	a1,a0,80006a7a <__SEGGER_RTL_vfprintf+0x88e>
80006a06:	4a81                	li	s5,0
80006a08:	a07d                	j	80006ab6 <__SEGGER_RTL_vfprintf+0x8ca>
80006a0a:	02600593          	li	a1,38
80006a0e:	54b2                	lw	s1,44(sp)
80006a10:	00b51d63          	bne	a0,a1,80006a2a <__SEGGER_RTL_vfprintf+0x83e>
80006a14:	1944f4d3          	fdiv.s	fs1,fs1,fs4
80006a18:	a839                	j	80006a36 <__SEGGER_RTL_vfprintf+0x84a>
80006a1a:	860515e3          	bnez	a0,80006284 <__SEGGER_RTL_vfprintf+0x98>
80006a1e:	ab41                	j	80006fae <__SEGGER_RTL_vfprintf+0xdc2>
80006a20:	0009a583          	lw	a1,0(s3)
80006a24:	00b50023          	sb	a1,0(a0)
80006a28:	a0b1                	j	80006a74 <__SEGGER_RTL_vfprintf+0x888>
80006a2a:	40a00533          	neg	a0,a0
80006a2e:	da6ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006a32:	10a4f4d3          	fmul.s	fs1,fs1,fa0
80006a36:	a134a553          	feq.s	a0,fs1,fs3
80006a3a:	16051563          	bnez	a0,80006ba4 <__SEGGER_RTL_vfprintf+0x9b8>
80006a3e:	20948553          	fmv.s	fa0,fs1
80006a42:	ad4ff0ef          	jal	80005d16 <__SEGGER_RTL_float32_isinf>
80006a46:	12050a63          	beqz	a0,80006b7a <__SEGGER_RTL_vfprintf+0x98e>
80006a4a:	a1349553          	flt.s	a0,fs1,fs3
80006a4e:	6589                	lui	a1,0x2
80006a50:	00bb75b3          	and	a1,s6,a1
80006a54:	4e050363          	beqz	a0,80006f3a <__SEGGER_RTL_vfprintf+0xd4e>
80006a58:	8000a537          	lui	a0,0x8000a
80006a5c:	4e150513          	addi	a0,a0,1249 # 8000a4e1 <.L.str.2>
80006a60:	4e058d63          	beqz	a1,80006f5a <__SEGGER_RTL_vfprintf+0xd6e>
80006a64:	80004537          	lui	a0,0x80004
80006a68:	a3b50513          	addi	a0,a0,-1477 # 80003a3b <.L.str.1>
80006a6c:	a1fd                	j	80006f5a <__SEGGER_RTL_vfprintf+0xd6e>
80006a6e:	c10c                	sw	a1,0(a0)
80006a70:	00052223          	sw	zero,4(a0)
80006a74:	0491                	addi	s1,s1,4
80006a76:	80fff06f          	j	80006284 <__SEGGER_RTL_vfprintf+0x98>
80006a7a:	fff54593          	not	a1,a0
80006a7e:	95d6                	add	a1,a1,s5
80006a80:	4641                	li	a2,16
80006a82:	8aae                	mv	s5,a1
80006a84:	00c5c363          	blt	a1,a2,80006a8a <__SEGGER_RTL_vfprintf+0x89e>
80006a88:	4ac1                	li	s5,16
80006a8a:	e695                	bnez	a3,80006ab6 <__SEGGER_RTL_vfprintf+0x8ca>
80006a8c:	c58d                	beqz	a1,80006ab6 <__SEGGER_RTL_vfprintf+0x8ca>
80006a8e:	8556                	mv	a0,s5
80006a90:	d44ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006a94:	10a4f7d3          	fmul.s	fa5,fs1,fa0
80006a98:	0177f553          	fadd.s	fa0,fa5,fs7
80006a9c:	6af020ef          	jal	8000994a <floorf>
80006aa0:	208405d3          	fmv.s	fa1,fs0
80006aa4:	abcff0ef          	jal	80005d60 <fmodf>
80006aa8:	a1352553          	feq.s	a0,fa0,fs3
80006aac:	c501                	beqz	a0,80006ab4 <__SEGGER_RTL_vfprintf+0x8c8>
80006aae:	1afd                	addi	s5,s5,-1
80006ab0:	fc0a9fe3          	bnez	s5,80006a8e <__SEGGER_RTL_vfprintf+0x8a2>
80006ab4:	4576                	lw	a0,92(sp)
80006ab6:	415005b3          	neg	a1,s5
80006aba:	1541                	addi	a0,a0,-16
80006abc:	00a5c363          	blt	a1,a0,80006ac2 <__SEGGER_RTL_vfprintf+0x8d6>
80006ac0:	852e                	mv	a0,a1
80006ac2:	d12ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006ac6:	557d                	li	a0,-1
80006ac8:	637020ef          	jal	800098fe <ldexpf>
80006acc:	4576                	lw	a0,92(sp)
80006ace:	00a4f4d3          	fadd.s	fs1,fs1,fa0
80006ad2:	0505                	addi	a0,a0,1
80006ad4:	d00ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006ad8:	4576                	lw	a0,92(sp)
80006ada:	a09505d3          	fle.s	a1,fa0,fs1
80006ade:	8c5e                	mv	s8,s7
80006ae0:	952e                	add	a0,a0,a1
80006ae2:	02054563          	bltz	a0,80006b0c <__SEGGER_RTL_vfprintf+0x920>
80006ae6:	45c5                	li	a1,17
80006ae8:	02b56663          	bltu	a0,a1,80006b14 <__SEGGER_RTL_vfprintf+0x928>
80006aec:	ff050593          	addi	a1,a0,-16
80006af0:	ceae                	sw	a1,92(sp)
80006af2:	40ad0533          	sub	a0,s10,a0
80006af6:	cdeff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006afa:	10a4f553          	fmul.s	fa0,fs1,fa0
80006afe:	513020ef          	jal	80009810 <__fixunssfdi>
80006b02:	842a                	mv	s0,a0
80006b04:	84ae                	mv	s1,a1
80006b06:	213984d3          	fmv.s	fs1,fs3
80006b0a:	a005                	j	80006b2a <__SEGGER_RTL_vfprintf+0x93e>
80006b0c:	4401                	li	s0,0
80006b0e:	4481                	li	s1,0
80006b10:	ce82                	sw	zero,92(sp)
80006b12:	a821                	j	80006b2a <__SEGGER_RTL_vfprintf+0x93e>
80006b14:	ce82                	sw	zero,92(sp)
80006b16:	20948553          	fmv.s	fa0,fs1
80006b1a:	4f7020ef          	jal	80009810 <__fixunssfdi>
80006b1e:	842a                	mv	s0,a0
80006b20:	84ae                	mv	s1,a1
80006b22:	854ff0ef          	jal	80005b76 <__floatundisf>
80006b26:	08a4f4d3          	fsub.s	fs1,fs1,fa0
80006b2a:	4b81                	li	s7,0
80006b2c:	bffb7a13          	andi	s4,s6,-1025
80006b30:	418a8533          	sub	a0,s5,s8
80006b34:	800035b7          	lui	a1,0x80003
80006b38:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006b3c:	05a1                	addi	a1,a1,8
80006b3e:	56a2                	lw	a3,40(sp)
80006b40:	41d0                	lw	a2,4(a1)
80006b42:	00c48563          	beq	s1,a2,80006b4c <__SEGGER_RTL_vfprintf+0x960>
80006b46:	00c4b633          	sltu	a2,s1,a2
80006b4a:	a021                	j	80006b52 <__SEGGER_RTL_vfprintf+0x966>
80006b4c:	4190                	lw	a2,0(a1)
80006b4e:	00c43633          	sltu	a2,s0,a2
80006b52:	0505                	addi	a0,a0,1
80006b54:	0b85                	addi	s7,s7,1
80006b56:	05a1                	addi	a1,a1,8
80006b58:	d665                	beqz	a2,80006b40 <__SEGGER_RTL_vfprintf+0x954>
80006b5a:	45f6                	lw	a1,92(sp)
80006b5c:	00dae633          	or	a2,s5,a3
80006b60:	060b7693          	andi	a3,s6,96
80006b64:	00163613          	seqz	a2,a2
80006b68:	00d036b3          	snez	a3,a3
80006b6c:	fff6c693          	not	a3,a3
80006b70:	9636                	add	a2,a2,a3
80006b72:	8e0d                	sub	a2,a2,a1
80006b74:	40a60c33          	sub	s8,a2,a0
80006b78:	aaa5                	j	80006cf0 <__SEGGER_RTL_vfprintf+0xb04>
80006b7a:	4576                	lw	a0,92(sp)
80006b7c:	a09405d3          	fle.s	a1,fs0,fs1
80006b80:	c981                	beqz	a1,80006b90 <__SEGGER_RTL_vfprintf+0x9a4>
80006b82:	1884f4d3          	fdiv.s	fs1,fs1,fs0
80006b86:	a09405d3          	fle.s	a1,fs0,fs1
80006b8a:	0505                	addi	a0,a0,1
80006b8c:	f9fd                	bnez	a1,80006b82 <__SEGGER_RTL_vfprintf+0x996>
80006b8e:	ceaa                	sw	a0,92(sp)
80006b90:	a15495d3          	flt.s	a1,fs1,fs5
80006b94:	c981                	beqz	a1,80006ba4 <__SEGGER_RTL_vfprintf+0x9b8>
80006b96:	1084f4d3          	fmul.s	fs1,fs1,fs0
80006b9a:	a15495d3          	flt.s	a1,fs1,fs5
80006b9e:	157d                	addi	a0,a0,-1
80006ba0:	f9fd                	bnez	a1,80006b96 <__SEGGER_RTL_vfprintf+0x9aa>
80006ba2:	ceaa                	sw	a0,92(sp)
80006ba4:	001ab513          	seqz	a0,s5
80006ba8:	5582                	lw	a1,32(sp)
80006baa:	8da1                	xor	a1,a1,s0
80006bac:	0015b593          	seqz	a1,a1
80006bb0:	40ba8ab3          	sub	s5,s5,a1
80006bb4:	157d                	addi	a0,a0,-1
80006bb6:	01557a33          	and	s4,a0,s5
80006bba:	41400533          	neg	a0,s4
80006bbe:	c16ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006bc2:	557d                	li	a0,-1
80006bc4:	53b020ef          	jal	800098fe <ldexpf>
80006bc8:	00a4f4d3          	fadd.s	fs1,fs1,fa0
80006bcc:	a0940553          	fle.s	a0,fs0,fs1
80006bd0:	c511                	beqz	a0,80006bdc <__SEGGER_RTL_vfprintf+0x9f0>
80006bd2:	4576                	lw	a0,92(sp)
80006bd4:	0505                	addi	a0,a0,1
80006bd6:	ceaa                	sw	a0,92(sp)
80006bd8:	1884f4d3          	fdiv.s	fs1,fs1,fs0
80006bdc:	060a0363          	beqz	s4,80006c42 <__SEGGER_RTL_vfprintf+0xa56>
80006be0:	5502                	lw	a0,32(sp)
80006be2:	c8050513          	addi	a0,a0,-896
80006be6:	00ab7533          	and	a0,s6,a0
80006bea:	45b2                	lw	a1,12(sp)
80006bec:	04b51c63          	bne	a0,a1,80006c44 <__SEGGER_RTL_vfprintf+0xa58>
80006bf0:	4541                	li	a0,16
80006bf2:	00aa4363          	blt	s4,a0,80006bf8 <__SEGGER_RTL_vfprintf+0xa0c>
80006bf6:	4a41                	li	s4,16
80006bf8:	8552                	mv	a0,s4
80006bfa:	bdaff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006bfe:	10a4f553          	fmul.s	fa0,fs1,fa0
80006c02:	40f020ef          	jal	80009810 <__fixunssfdi>
80006c06:	84aa                	mv	s1,a0
80006c08:	8d4d                	or	a0,a0,a1
80006c0a:	cd05                	beqz	a0,80006c42 <__SEGGER_RTL_vfprintf+0xa56>
80006c0c:	842e                	mv	s0,a1
80006c0e:	4629                	li	a2,10
80006c10:	8526                	mv	a0,s1
80006c12:	85a2                	mv	a1,s0
80006c14:	4681                	li	a3,0
80006c16:	5ad020ef          	jal	800099c2 <__udivdi3>
80006c1a:	03258633          	mul	a2,a1,s2
80006c1e:	032536b3          	mulhu	a3,a0,s2
80006c22:	9636                	add	a2,a2,a3
80006c24:	032506b3          	mul	a3,a0,s2
80006c28:	8c11                	sub	s0,s0,a2
80006c2a:	00d4b633          	sltu	a2,s1,a3
80006c2e:	8c11                	sub	s0,s0,a2
80006c30:	8c95                	sub	s1,s1,a3
80006c32:	8c45                	or	s0,s0,s1
80006c34:	32041663          	bnez	s0,80006f60 <__SEGGER_RTL_vfprintf+0xd74>
80006c38:	1a7d                	addi	s4,s4,-1
80006c3a:	84aa                	mv	s1,a0
80006c3c:	842e                	mv	s0,a1
80006c3e:	fc0a18e3          	bnez	s4,80006c0e <__SEGGER_RTL_vfprintf+0xa22>
80006c42:	4a81                	li	s5,0
80006c44:	080b7593          	andi	a1,s6,128
80006c48:	415b8633          	sub	a2,s7,s5
80006c4c:	4576                	lw	a0,92(sp)
80006c4e:	00bae5b3          	or	a1,s5,a1
80006c52:	00b035b3          	snez	a1,a1
80006c56:	40b605b3          	sub	a1,a2,a1
80006c5a:	013b1613          	slli	a2,s6,0x13
80006c5e:	15ed                	addi	a1,a1,-5
80006c60:	00064463          	bltz	a2,80006c68 <__SEGGER_RTL_vfprintf+0xa7c>
80006c64:	4b85                	li	s7,1
80006c66:	a891                	j	80006cba <__SEGGER_RTL_vfprintf+0xace>
80006c68:	4622                	lw	a2,8(sp)
80006c6a:	02c51633          	mulh	a2,a0,a2
80006c6e:	01f65693          	srli	a3,a2,0x1f
80006c72:	9636                	add	a2,a2,a3
80006c74:	00161693          	slli	a3,a2,0x1
80006c78:	40c50633          	sub	a2,a0,a2
80006c7c:	8e15                	sub	a2,a2,a3
80006c7e:	0609                	addi	a2,a2,2
80006c80:	060a                	slli	a2,a2,0x2
80006c82:	800036b7          	lui	a3,0x80003
80006c86:	46c68693          	addi	a3,a3,1132 # 8000346c <.LJTI0_3>
80006c8a:	9636                	add	a2,a2,a3
80006c8c:	4218                	lw	a4,0(a2)
80006c8e:	4609                	li	a2,2
80006c90:	56fd                	li	a3,-1
80006c92:	4b85                	li	s7,1
80006c94:	208407d3          	fmv.s	fa5,fs0
80006c98:	8702                	jr	a4
80006c9a:	460d                	li	a2,3
80006c9c:	56f9                	li	a3,-2
80006c9e:	216b07d3          	fmv.s	fa5,fs6
80006ca2:	10f4f4d3          	fmul.s	fs1,fs1,fa5
80006ca6:	9536                	add	a0,a0,a3
80006ca8:	ceaa                	sw	a0,92(sp)
80006caa:	95b6                	add	a1,a1,a3
80006cac:	8bb2                	mv	s7,a2
80006cae:	01502633          	sgtz	a2,s5
80006cb2:	40c00633          	neg	a2,a2
80006cb6:	01567ab3          	and	s5,a2,s5
80006cba:	4652                	lw	a2,20(sp)
80006cbc:	00cb7a33          	and	s4,s6,a2
80006cc0:	060b7613          	andi	a2,s6,96
80006cc4:	00c03633          	snez	a2,a2
80006cc8:	40c58433          	sub	s0,a1,a2
80006ccc:	9daff0ef          	jal	80005ea6 <abs>
80006cd0:	06452513          	slti	a0,a0,100
80006cd4:	00154513          	xori	a0,a0,1
80006cd8:	40a40c33          	sub	s8,s0,a0
80006cdc:	20948553          	fmv.s	fa0,fs1
80006ce0:	331020ef          	jal	80009810 <__fixunssfdi>
80006ce4:	842a                	mv	s0,a0
80006ce6:	84ae                	mv	s1,a1
80006ce8:	e8ffe0ef          	jal	80005b76 <__floatundisf>
80006cec:	08a4f4d3          	fsub.s	fs1,fs1,fa0
80006cf0:	01802533          	sgtz	a0,s8
80006cf4:	40a00533          	neg	a0,a0
80006cf8:	210a7593          	andi	a1,s4,528
80006cfc:	01857b33          	and	s6,a0,s8
80006d00:	e999                	bnez	a1,80006d16 <__SEGGER_RTL_vfprintf+0xb2a>
80006d02:	01805a63          	blez	s8,80006d16 <__SEGGER_RTL_vfprintf+0xb2a>
80006d06:	1b7d                	addi	s6,s6,-1
80006d08:	02000593          	li	a1,32
80006d0c:	854e                	mv	a0,s3
80006d0e:	b08ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006d12:	fe0b1ae3          	bnez	s6,80006d06 <__SEGGER_RTL_vfprintf+0xb1a>
80006d16:	05e00c13          	li	s8,94
80006d1a:	020a7593          	andi	a1,s4,32
80006d1e:	040a7513          	andi	a0,s4,64
80006d22:	e589                	bnez	a1,80006d2c <__SEGGER_RTL_vfprintf+0xb40>
80006d24:	cd09                	beqz	a0,80006d3e <__SEGGER_RTL_vfprintf+0xb52>
80006d26:	02000593          	li	a1,32
80006d2a:	a039                	j	80006d38 <__SEGGER_RTL_vfprintf+0xb4c>
80006d2c:	c501                	beqz	a0,80006d34 <__SEGGER_RTL_vfprintf+0xb48>
80006d2e:	02d00593          	li	a1,45
80006d32:	a019                	j	80006d38 <__SEGGER_RTL_vfprintf+0xb4c>
80006d34:	02b00593          	li	a1,43
80006d38:	854e                	mv	a0,s3
80006d3a:	adcff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006d3e:	010a7513          	andi	a0,s4,16
80006d42:	e919                	bnez	a0,80006d58 <__SEGGER_RTL_vfprintf+0xb6c>
80006d44:	000b0a63          	beqz	s6,80006d58 <__SEGGER_RTL_vfprintf+0xb6c>
80006d48:	1b7d                	addi	s6,s6,-1
80006d4a:	03000593          	li	a1,48
80006d4e:	854e                	mv	a0,s3
80006d50:	ac6ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006d54:	fe0b1ae3          	bnez	s6,80006d48 <__SEGGER_RTL_vfprintf+0xb5c>
80006d58:	1bfd                	addi	s7,s7,-1
80006d5a:	003b9513          	slli	a0,s7,0x3
80006d5e:	800035b7          	lui	a1,0x80003
80006d62:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006d66:	95aa                	add	a1,a1,a0
80006d68:	41c8                	lw	a0,4(a1)
80006d6a:	418c                	lw	a1,0(a1)
80006d6c:	02a48863          	beq	s1,a0,80006d9c <__SEGGER_RTL_vfprintf+0xbb0>
80006d70:	00a4b633          	sltu	a2,s1,a0
80006d74:	e61d                	bnez	a2,80006da2 <__SEGGER_RTL_vfprintf+0xbb6>
80006d76:	03000613          	li	a2,48
80006d7a:	00b436b3          	sltu	a3,s0,a1
80006d7e:	8c89                	sub	s1,s1,a0
80006d80:	8c95                	sub	s1,s1,a3
80006d82:	8c0d                	sub	s0,s0,a1
80006d84:	00a48563          	beq	s1,a0,80006d8e <__SEGGER_RTL_vfprintf+0xba2>
80006d88:	00a4b6b3          	sltu	a3,s1,a0
80006d8c:	a019                	j	80006d92 <__SEGGER_RTL_vfprintf+0xba6>
80006d8e:	00b436b3          	sltu	a3,s0,a1
80006d92:	0605                	addi	a2,a2,1
80006d94:	d2fd                	beqz	a3,80006d7a <__SEGGER_RTL_vfprintf+0xb8e>
80006d96:	0ff67593          	zext.b	a1,a2
80006d9a:	a031                	j	80006da6 <__SEGGER_RTL_vfprintf+0xbba>
80006d9c:	00b43633          	sltu	a2,s0,a1
80006da0:	da79                	beqz	a2,80006d76 <__SEGGER_RTL_vfprintf+0xb8a>
80006da2:	03000593          	li	a1,48
80006da6:	854e                	mv	a0,s3
80006da8:	a6eff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006dac:	fa0b96e3          	bnez	s7,80006d58 <__SEGGER_RTL_vfprintf+0xb6c>
80006db0:	5502                	lw	a0,32(sp)
80006db2:	c0050513          	addi	a0,a0,-1024
80006db6:	00aa7433          	and	s0,s4,a0
80006dba:	cc01                	beqz	s0,80006dd2 <__SEGGER_RTL_vfprintf+0xbe6>
80006dbc:	4576                	lw	a0,92(sp)
80006dbe:	00a05a63          	blez	a0,80006dd2 <__SEGGER_RTL_vfprintf+0xbe6>
80006dc2:	157d                	addi	a0,a0,-1
80006dc4:	ceaa                	sw	a0,92(sp)
80006dc6:	03000593          	li	a1,48
80006dca:	854e                	mv	a0,s3
80006dcc:	a4aff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006dd0:	b7f5                	j	80006dbc <__SEGGER_RTL_vfprintf+0xbd0>
80006dd2:	080a7513          	andi	a0,s4,128
80006dd6:	00aae533          	or	a0,s5,a0
80006dda:	54b2                	lw	s1,44(sp)
80006ddc:	cd55                	beqz	a0,80006e98 <__SEGGER_RTL_vfprintf+0xcac>
80006dde:	02e00593          	li	a1,46
80006de2:	854e                	mv	a0,s3
80006de4:	a32ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006de8:	45c1                	li	a1,16
80006dea:	8556                	mv	a0,s5
80006dec:	00bac363          	blt	s5,a1,80006df2 <__SEGGER_RTL_vfprintf+0xc06>
80006df0:	4541                	li	a0,16
80006df2:	00a025b3          	sgtz	a1,a0
80006df6:	4676                	lw	a2,92(sp)
80006df8:	40b005b3          	neg	a1,a1
80006dfc:	00a5fbb3          	and	s7,a1,a0
80006e00:	00143513          	seqz	a0,s0
80006e04:	157d                	addi	a0,a0,-1
80006e06:	8d71                	and	a0,a0,a2
80006e08:	40ab8533          	sub	a0,s7,a0
80006e0c:	9c8ff0ef          	jal	80005fd4 <__SEGGER_RTL_pow10f>
80006e10:	07505563          	blez	s5,80006e7a <__SEGGER_RTL_vfprintf+0xc8e>
80006e14:	10a4f553          	fmul.s	fa0,fs1,fa0
80006e18:	1f9020ef          	jal	80009810 <__fixunssfdi>
80006e1c:	842a                	mv	s0,a0
80006e1e:	84ae                	mv	s1,a1
80006e20:	8c5e                	mv	s8,s7
80006e22:	1c7d                	addi	s8,s8,-1
80006e24:	003c1513          	slli	a0,s8,0x3
80006e28:	800035b7          	lui	a1,0x80003
80006e2c:	07058593          	addi	a1,a1,112 # 80003070 <__SEGGER_RTL_ipow10>
80006e30:	95aa                	add	a1,a1,a0
80006e32:	41c8                	lw	a0,4(a1)
80006e34:	418c                	lw	a1,0(a1)
80006e36:	02a48863          	beq	s1,a0,80006e66 <__SEGGER_RTL_vfprintf+0xc7a>
80006e3a:	00a4b633          	sltu	a2,s1,a0
80006e3e:	e61d                	bnez	a2,80006e6c <__SEGGER_RTL_vfprintf+0xc80>
80006e40:	03000613          	li	a2,48
80006e44:	00b436b3          	sltu	a3,s0,a1
80006e48:	8c89                	sub	s1,s1,a0
80006e4a:	8c95                	sub	s1,s1,a3
80006e4c:	8c0d                	sub	s0,s0,a1
80006e4e:	00a48563          	beq	s1,a0,80006e58 <__SEGGER_RTL_vfprintf+0xc6c>
80006e52:	00a4b6b3          	sltu	a3,s1,a0
80006e56:	a019                	j	80006e5c <__SEGGER_RTL_vfprintf+0xc70>
80006e58:	00b436b3          	sltu	a3,s0,a1
80006e5c:	0605                	addi	a2,a2,1
80006e5e:	d2fd                	beqz	a3,80006e44 <__SEGGER_RTL_vfprintf+0xc58>
80006e60:	0ff67593          	zext.b	a1,a2
80006e64:	a031                	j	80006e70 <__SEGGER_RTL_vfprintf+0xc84>
80006e66:	00b43633          	sltu	a2,s0,a1
80006e6a:	da79                	beqz	a2,80006e40 <__SEGGER_RTL_vfprintf+0xc54>
80006e6c:	03000593          	li	a1,48
80006e70:	854e                	mv	a0,s3
80006e72:	9a4ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006e76:	fa0c16e3          	bnez	s8,80006e22 <__SEGGER_RTL_vfprintf+0xc36>
80006e7a:	417a8533          	sub	a0,s5,s7
80006e7e:	05e00c13          	li	s8,94
80006e82:	54b2                	lw	s1,44(sp)
80006e84:	c911                	beqz	a0,80006e98 <__SEGGER_RTL_vfprintf+0xcac>
80006e86:	415b8433          	sub	s0,s7,s5
80006e8a:	03000593          	li	a1,48
80006e8e:	854e                	mv	a0,s3
80006e90:	986ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006e94:	0405                	addi	s0,s0,1
80006e96:	f875                	bnez	s0,80006e8a <__SEGGER_RTL_vfprintf+0xc9e>
80006e98:	400a7513          	andi	a0,s4,1024
80006e9c:	c579                	beqz	a0,80006f6a <__SEGGER_RTL_vfprintf+0xd7e>
80006e9e:	0a4a                	slli	s4,s4,0x12
80006ea0:	41fa5513          	srai	a0,s4,0x1f
80006ea4:	9901                	andi	a0,a0,-32
80006ea6:	06550593          	addi	a1,a0,101
80006eaa:	854e                	mv	a0,s3
80006eac:	96aff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006eb0:	4576                	lw	a0,92(sp)
80006eb2:	00054963          	bltz	a0,80006ec4 <__SEGGER_RTL_vfprintf+0xcd8>
80006eb6:	02b00593          	li	a1,43
80006eba:	854e                	mv	a0,s3
80006ebc:	95aff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006ec0:	4576                	lw	a0,92(sp)
80006ec2:	a811                	j	80006ed6 <__SEGGER_RTL_vfprintf+0xcea>
80006ec4:	02d00593          	li	a1,45
80006ec8:	854e                	mv	a0,s3
80006eca:	94cff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006ece:	4576                	lw	a0,92(sp)
80006ed0:	40a00533          	neg	a0,a0
80006ed4:	ceaa                	sw	a0,92(sp)
80006ed6:	06400493          	li	s1,100
80006eda:	02954663          	blt	a0,s1,80006f06 <__SEGGER_RTL_vfprintf+0xd1a>
80006ede:	4442                	lw	s0,16(sp)
80006ee0:	02853533          	mulhu	a0,a0,s0
80006ee4:	8115                	srli	a0,a0,0x5
80006ee6:	03050593          	addi	a1,a0,48
80006eea:	854e                	mv	a0,s3
80006eec:	92aff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006ef0:	4576                	lw	a0,92(sp)
80006ef2:	028515b3          	mulh	a1,a0,s0
80006ef6:	01f5d613          	srli	a2,a1,0x1f
80006efa:	8595                	srai	a1,a1,0x5
80006efc:	95b2                	add	a1,a1,a2
80006efe:	029585b3          	mul	a1,a1,s1
80006f02:	8d0d                	sub	a0,a0,a1
80006f04:	ceaa                	sw	a0,92(sp)
80006f06:	54b2                	lw	s1,44(sp)
80006f08:	4462                	lw	s0,24(sp)
80006f0a:	02851533          	mulh	a0,a0,s0
80006f0e:	01f55593          	srli	a1,a0,0x1f
80006f12:	8509                	srai	a0,a0,0x2
80006f14:	952e                	add	a0,a0,a1
80006f16:	03050593          	addi	a1,a0,48
80006f1a:	854e                	mv	a0,s3
80006f1c:	8faff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006f20:	4576                	lw	a0,92(sp)
80006f22:	028515b3          	mulh	a1,a0,s0
80006f26:	01f5d613          	srli	a2,a1,0x1f
80006f2a:	8589                	srai	a1,a1,0x2
80006f2c:	95b2                	add	a1,a1,a2
80006f2e:	032585b3          	mul	a1,a1,s2
80006f32:	8d0d                	sub	a0,a0,a1
80006f34:	03050593          	addi	a1,a0,48
80006f38:	a035                	j	80006f64 <__SEGGER_RTL_vfprintf+0xd78>
80006f3a:	c591                	beqz	a1,80006f46 <__SEGGER_RTL_vfprintf+0xd5a>
80006f3c:	8000a5b7          	lui	a1,0x8000a
80006f40:	4e658593          	addi	a1,a1,1254 # 8000a4e6 <.L.str.3>
80006f44:	a029                	j	80006f4e <__SEGGER_RTL_vfprintf+0xd62>
80006f46:	8000a5b7          	lui	a1,0x8000a
80006f4a:	4eb58593          	addi	a1,a1,1259 # 8000a4eb <.L.str.4>
80006f4e:	00158513          	addi	a0,a1,1
80006f52:	020b7613          	andi	a2,s6,32
80006f56:	c211                	beqz	a2,80006f5a <__SEGGER_RTL_vfprintf+0xd6e>
80006f58:	852e                	mv	a0,a1
80006f5a:	effb7b13          	andi	s6,s6,-257
80006f5e:	b8d1                	j	80006832 <__SEGGER_RTL_vfprintf+0x646>
80006f60:	8ad2                	mv	s5,s4
80006f62:	b1cd                	j	80006c44 <__SEGGER_RTL_vfprintf+0xa58>
80006f64:	854e                	mv	a0,s3
80006f66:	8b0ff0ef          	jal	80006016 <__SEGGER_RTL_putc>
80006f6a:	b00b0d63          	beqz	s6,80006284 <__SEGGER_RTL_vfprintf+0x98>
80006f6e:	1b7d                	addi	s6,s6,-1
80006f70:	02000593          	li	a1,32
80006f74:	bfc5                	j	80006f64 <__SEGGER_RTL_vfprintf+0xd78>
80006f76:	00c9a503          	lw	a0,12(s3)
80006f7a:	c911                	beqz	a0,80006f8e <__SEGGER_RTL_vfprintf+0xda2>
80006f7c:	0009a583          	lw	a1,0(s3)
80006f80:	0049a603          	lw	a2,4(s3)
80006f84:	00c5f563          	bgeu	a1,a2,80006f8e <__SEGGER_RTL_vfprintf+0xda2>
80006f88:	952e                	add	a0,a0,a1
80006f8a:	00050023          	sb	zero,0(a0)
80006f8e:	854e                	mv	a0,s3
80006f90:	926ff0ef          	jal	800060b6 <__SEGGER_RTL_prin_flush>
80006f94:	0009a503          	lw	a0,0(s3)
80006f98:	7476                	flw	fs0,124(sp)
80006f9a:	74e6                	flw	fs1,120(sp)
80006f9c:	7956                	flw	fs2,116(sp)
80006f9e:	79c6                	flw	fs3,112(sp)
80006fa0:	7a36                	flw	fs4,108(sp)
80006fa2:	7aa6                	flw	fs5,104(sp)
80006fa4:	7b16                	flw	fs6,100(sp)
80006fa6:	7b86                	flw	fs7,96(sp)
80006fa8:	6109                	addi	sp,sp,128
80006faa:	7520206f          	j	800096fc <__riscv_restore_12>
80006fae:	854e                	mv	a0,s3
80006fb0:	906ff0ef          	jal	800060b6 <__SEGGER_RTL_prin_flush>
80006fb4:	557d                	li	a0,-1
80006fb6:	b7cd                	j	80006f98 <__SEGGER_RTL_vfprintf+0xdac>

Disassembly of section .segger.init.__SEGGER_init_heap:

80006fb8 <__SEGGER_init_heap>:
80006fb8:	00200537          	lui	a0,0x200
80006fbc:	24850513          	addi	a0,a0,584 # 200248 <__heap_start__>

80006fc0 <.Lpcrel_hi1>:
80006fc0:	002045b7          	lui	a1,0x204
80006fc4:	24858593          	addi	a1,a1,584 # 204248 <__heap_end__>
80006fc8:	8d89                	sub	a1,a1,a0
80006fca:	a009                	j	80006fcc <__SEGGER_RTL_init_heap>

Disassembly of section .text.libc.__SEGGER_RTL_init_heap:

80006fcc <__SEGGER_RTL_init_heap>:
80006fcc:	4621                	li	a2,8
80006fce:	00c5e763          	bltu	a1,a2,80006fdc <__SEGGER_RTL_init_heap+0x10>
80006fd2:	8aa1a223          	sw	a0,-1884(gp) # 12000a4 <__SEGGER_RTL_heap_globals.0>
80006fd6:	00052023          	sw	zero,0(a0)
80006fda:	c14c                	sw	a1,4(a0)
80006fdc:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_toupper:

80006fde <__SEGGER_RTL_ascii_toupper>:
80006fde:	f9f50593          	addi	a1,a0,-97
80006fe2:	01a5b593          	sltiu	a1,a1,26
80006fe6:	40b005b3          	neg	a1,a1
80006fea:	9981                	andi	a1,a1,-32
80006fec:	952e                	add	a0,a0,a1
80006fee:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_tolower:

80006ff0 <__SEGGER_RTL_ascii_tolower>:
80006ff0:	fbf50593          	addi	a1,a0,-65
80006ff4:	01a5b593          	sltiu	a1,a1,26
80006ff8:	0596                	slli	a1,a1,0x5
80006ffa:	8d4d                	or	a0,a0,a1
80006ffc:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towupper:

80006ffe <__SEGGER_RTL_ascii_towupper>:
80006ffe:	f9f50593          	addi	a1,a0,-97
80007002:	01a5b593          	sltiu	a1,a1,26
80007006:	40b005b3          	neg	a1,a1
8000700a:	9981                	andi	a1,a1,-32
8000700c:	952e                	add	a0,a0,a1
8000700e:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_towlower:

80007010 <__SEGGER_RTL_ascii_towlower>:
80007010:	fbf50593          	addi	a1,a0,-65
80007014:	01a5b593          	sltiu	a1,a1,26
80007018:	0596                	slli	a1,a1,0x5
8000701a:	8d4d                	or	a0,a0,a1
8000701c:	8082                	ret

Disassembly of section .text.pwmv2_get_default_config:

8000701e <pwmv2_get_default_config>:
{
8000701e:	7179                	addi	sp,sp,-48
80007020:	c62a                	sw	a0,12(sp)
    *config = (pwmv2_config_t){0};
80007022:	47b2                	lw	a5,12(sp)
80007024:	0007a023          	sw	zero,0(a5)
80007028:	0007a223          	sw	zero,4(a5)
8000702c:	0007a423          	sw	zero,8(a5)
80007030:	0007a623          	sw	zero,12(a5)
80007034:	0007a823          	sw	zero,16(a5)
80007038:	0007aa23          	sw	zero,20(a5)
8000703c:	0007ac23          	sw	zero,24(a5)
}
80007040:	0001                	nop
80007042:	6145                	addi	sp,sp,48
80007044:	8082                	ret

Disassembly of section .text.pwmv2_issue_shadow_register_lock_event:

80007046 <pwmv2_issue_shadow_register_lock_event>:
{
80007046:	1141                	addi	sp,sp,-16
80007048:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
8000704a:	47b2                	lw	a5,12(sp)
8000704c:	5ff8                	lw	a4,124(a5)
8000704e:	800007b7          	lui	a5,0x80000
80007052:	8f5d                	or	a4,a4,a5
80007054:	47b2                	lw	a5,12(sp)
80007056:	dff8                	sw	a4,124(a5)
}
80007058:	0001                	nop
8000705a:	0141                	addi	sp,sp,16
8000705c:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

8000705e <pwmv2_shadow_register_lock>:
{
8000705e:	1141                	addi	sp,sp,-16
80007060:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
80007062:	47b2                	lw	a5,12(sp)
80007064:	5ff8                	lw	a4,124(a5)
80007066:	800007b7          	lui	a5,0x80000
8000706a:	8f5d                	or	a4,a4,a5
8000706c:	47b2                	lw	a5,12(sp)
8000706e:	dff8                	sw	a4,124(a5)
}
80007070:	0001                	nop
80007072:	0141                	addi	sp,sp,16
80007074:	8082                	ret

Disassembly of section .text.pwmv2_enable_multi_counter_sync:

80007076 <pwmv2_enable_multi_counter_sync>:
{
80007076:	1141                	addi	sp,sp,-16
80007078:	c62a                	sw	a0,12(sp)
8000707a:	87ae                	mv	a5,a1
8000707c:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG &= ~(PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask));
80007080:	47b2                	lw	a5,12(sp)
80007082:	5407a703          	lw	a4,1344(a5) # 80000540 <__NOR_CFG_OPTION_segment_used_end__+0x130>
80007086:	00b14783          	lbu	a5,11(sp)
8000708a:	8bbd                	andi	a5,a5,15
8000708c:	fff7c793          	not	a5,a5
80007090:	8f7d                	and	a4,a4,a5
80007092:	47b2                	lw	a5,12(sp)
80007094:	54e7a023          	sw	a4,1344(a5)
    fencerw();
80007098:	0330000f          	fence	rw,rw
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_ENABLE_SET(mask);
8000709c:	47b2                	lw	a5,12(sp)
8000709e:	5407a703          	lw	a4,1344(a5)
800070a2:	00b14783          	lbu	a5,11(sp)
800070a6:	8bbd                	andi	a5,a5,15
800070a8:	8f5d                	or	a4,a4,a5
800070aa:	47b2                	lw	a5,12(sp)
800070ac:	54e7a023          	sw	a4,1344(a5)
}
800070b0:	0001                	nop
800070b2:	0141                	addi	sp,sp,16
800070b4:	8082                	ret

Disassembly of section .text.pwmv2_start_pwm_output_sync:

800070b6 <pwmv2_start_pwm_output_sync>:
{
800070b6:	1141                	addi	sp,sp,-16
800070b8:	c62a                	sw	a0,12(sp)
800070ba:	87ae                	mv	a5,a1
800070bc:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_CNT_SW_START_SET(mask);
800070c0:	47b2                	lw	a5,12(sp)
800070c2:	5407a703          	lw	a4,1344(a5)
800070c6:	00b14783          	lbu	a5,11(sp)
800070ca:	01079693          	slli	a3,a5,0x10
800070ce:	000f07b7          	lui	a5,0xf0
800070d2:	8ff5                	and	a5,a5,a3
800070d4:	8f5d                	or	a4,a4,a5
800070d6:	47b2                	lw	a5,12(sp)
800070d8:	54e7a023          	sw	a4,1344(a5) # f0540 <__AXI_SRAM_segment_size__+0x70540>
}
800070dc:	0001                	nop
800070de:	0141                	addi	sp,sp,16
800070e0:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

800070e2 <pwmv2_set_shadow_val>:
{
800070e2:	1141                	addi	sp,sp,-16
800070e4:	c62a                	sw	a0,12(sp)
800070e6:	87ae                	mv	a5,a1
800070e8:	c232                	sw	a2,4(sp)
800070ea:	00f105a3          	sb	a5,11(sp)
800070ee:	87b6                	mv	a5,a3
800070f0:	00f10523          	sb	a5,10(sp)
800070f4:	87ba                	mv	a5,a4
800070f6:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
800070fa:	4792                	lw	a5,4(sp)
800070fc:	00879713          	slli	a4,a5,0x8
80007100:	00914783          	lbu	a5,9(sp)
80007104:	079e                	slli	a5,a5,0x7
80007106:	00f766b3          	or	a3,a4,a5
8000710a:	00a14703          	lbu	a4,10(sp)
8000710e:	00b14783          	lbu	a5,11(sp)
80007112:	8f55                	or	a4,a4,a3
80007114:	46b2                	lw	a3,12(sp)
80007116:	078a                	slli	a5,a5,0x2
80007118:	97b6                	add	a5,a5,a3
8000711a:	c798                	sw	a4,8(a5)
}
8000711c:	0001                	nop
8000711e:	0141                	addi	sp,sp,16
80007120:	8082                	ret

Disassembly of section .text.pwmv2_set_reload_update_time:

80007122 <pwmv2_set_reload_update_time>:
{
80007122:	1141                	addi	sp,sp,-16
80007124:	c62a                	sw	a0,12(sp)
80007126:	87ae                	mv	a5,a1
80007128:	8732                	mv	a4,a2
8000712a:	00f105a3          	sb	a5,11(sp)
8000712e:	87ba                	mv	a5,a4
80007130:	00f10523          	sb	a5,10(sp)
    pwm_x->CNT[counter].CFG0 = (pwm_x->CNT[counter].CFG0 & ~(PWMV2_CNT_CFG0_RLD_UPDATE_TIME_MASK)) | PWMV2_CNT_CFG0_RLD_UPDATE_TIME_SET(update);
80007134:	00b14783          	lbu	a5,11(sp)
80007138:	4732                	lw	a4,12(sp)
8000713a:	05078793          	addi	a5,a5,80
8000713e:	0792                	slli	a5,a5,0x4
80007140:	97ba                	add	a5,a5,a4
80007142:	439c                	lw	a5,0(a5)
80007144:	cff7f693          	andi	a3,a5,-769
80007148:	00a14783          	lbu	a5,10(sp)
8000714c:	07a2                	slli	a5,a5,0x8
8000714e:	3007f713          	andi	a4,a5,768
80007152:	00b14783          	lbu	a5,11(sp)
80007156:	8f55                	or	a4,a4,a3
80007158:	46b2                	lw	a3,12(sp)
8000715a:	05078793          	addi	a5,a5,80
8000715e:	0792                	slli	a5,a5,0x4
80007160:	97b6                	add	a5,a5,a3
80007162:	c398                	sw	a4,0(a5)
}
80007164:	0001                	nop
80007166:	0141                	addi	sp,sp,16
80007168:	8082                	ret

Disassembly of section .text.pwmv2_reset_counter:

8000716a <pwmv2_reset_counter>:
{
8000716a:	1141                	addi	sp,sp,-16
8000716c:	c62a                	sw	a0,12(sp)
8000716e:	87ae                	mv	a5,a1
80007170:	00f105a3          	sb	a5,11(sp)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_SET((1 << counter));
80007174:	47b2                	lw	a5,12(sp)
80007176:	5407a703          	lw	a4,1344(a5)
8000717a:	00b14783          	lbu	a5,11(sp)
8000717e:	4685                	li	a3,1
80007180:	00f697b3          	sll	a5,a3,a5
80007184:	00879693          	slli	a3,a5,0x8
80007188:	6785                	lui	a5,0x1
8000718a:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
8000718e:	8ff5                	and	a5,a5,a3
80007190:	8f5d                	or	a4,a4,a5
80007192:	47b2                	lw	a5,12(sp)
80007194:	54e7a023          	sw	a4,1344(a5)
}
80007198:	0001                	nop
8000719a:	0141                	addi	sp,sp,16
8000719c:	8082                	ret

Disassembly of section .text.adc16_get_status_flags:

8000719e <adc16_get_status_flags>:
 * @param[in] ptr An ADC16 peripheral base address.
 * @return A mask indicating all corresponding interrupt statuses.
 * @retval A mask. Please refer to @ref adc16_irq_event_t.
 */
static inline uint32_t adc16_get_status_flags(ADC16_Type *ptr)
{
8000719e:	1141                	addi	sp,sp,-16
800071a0:	c62a                	sw	a0,12(sp)
    return ptr->INT_STS;
800071a2:	4732                	lw	a4,12(sp)
800071a4:	6785                	lui	a5,0x1
800071a6:	97ba                	add	a5,a5,a4
800071a8:	1107a783          	lw	a5,272(a5) # 1110 <__NOR_CFG_OPTION_segment_size__+0x510>
}
800071ac:	853e                	mv	a0,a5
800071ae:	0141                	addi	sp,sp,16
800071b0:	8082                	ret

Disassembly of section .text.adc16_clear_status_flags:

800071b2 <adc16_clear_status_flags>:
 * @param[in] mask A mask that means the specified flags to be cleared. Please refer to @ref adc16_irq_event_t.
 *
 * @note Only the specified flags can be cleared by writing the INT_STS register.
 */
static inline void adc16_clear_status_flags(ADC16_Type *ptr, uint32_t mask)
{
800071b2:	1141                	addi	sp,sp,-16
800071b4:	c62a                	sw	a0,12(sp)
800071b6:	c42e                	sw	a1,8(sp)
    ptr->INT_STS = mask;
800071b8:	4732                	lw	a4,12(sp)
800071ba:	6785                	lui	a5,0x1
800071bc:	97ba                	add	a5,a5,a4
800071be:	4722                	lw	a4,8(sp)
800071c0:	10e7a823          	sw	a4,272(a5) # 1110 <__NOR_CFG_OPTION_segment_size__+0x510>
}
800071c4:	0001                	nop
800071c6:	0141                	addi	sp,sp,16
800071c8:	8082                	ret

Disassembly of section .text.adc16_enable_interrupts:

800071ca <adc16_enable_interrupts>:
 *
 * @param[in] ptr An ADC16 peripheral base address.
 * @param[in] mask A mask indicating the specified ADC interrupt events. Please refer to @ref adc16_irq_event_t.
 */
static inline void adc16_enable_interrupts(ADC16_Type *ptr, uint32_t mask)
{
800071ca:	1141                	addi	sp,sp,-16
800071cc:	c62a                	sw	a0,12(sp)
800071ce:	c42e                	sw	a1,8(sp)
    ptr->INT_EN |= mask;
800071d0:	4732                	lw	a4,12(sp)
800071d2:	6785                	lui	a5,0x1
800071d4:	97ba                	add	a5,a5,a4
800071d6:	1147a703          	lw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
800071da:	47a2                	lw	a5,8(sp)
800071dc:	8f5d                	or	a4,a4,a5
800071de:	46b2                	lw	a3,12(sp)
800071e0:	6785                	lui	a5,0x1
800071e2:	97b6                	add	a5,a5,a3
800071e4:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
}
800071e8:	0001                	nop
800071ea:	0141                	addi	sp,sp,16
800071ec:	8082                	ret

Disassembly of section .text.hpm_adc_init_default_config:

800071ee <hpm_adc_init_default_config>:
{
800071ee:	1101                	addi	sp,sp,-32
800071f0:	ce06                	sw	ra,28(sp)
800071f2:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
800071f4:	47b2                	lw	a5,12(sp)
800071f6:	0007c703          	lbu	a4,0(a5)
800071fa:	4785                	li	a5,1
800071fc:	00f70d63          	beq	a4,a5,80007216 <.L29>
    } else if (config->module == adc_module_adc16) {
80007200:	47b2                	lw	a5,12(sp)
80007202:	0007c703          	lbu	a4,0(a5)
80007206:	4789                	li	a5,2
80007208:	00f71763          	bne	a4,a5,80007216 <.L29>
        adc16_get_default_config(&config->config.adc16);
8000720c:	47b2                	lw	a5,12(sp)
8000720e:	07a1                	addi	a5,a5,8
80007210:	853e                	mv	a0,a5
80007212:	d02fe0ef          	jal	80005714 <adc16_get_default_config>

80007216 <.L29>:
}
80007216:	0001                	nop
80007218:	40f2                	lw	ra,28(sp)
8000721a:	6105                	addi	sp,sp,32
8000721c:	8082                	ret

Disassembly of section .text.hpm_adc_init_channel_default_config:

8000721e <hpm_adc_init_channel_default_config>:
{
8000721e:	1101                	addi	sp,sp,-32
80007220:	ce06                	sw	ra,28(sp)
80007222:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007224:	47b2                	lw	a5,12(sp)
80007226:	0007c703          	lbu	a4,0(a5)
8000722a:	4785                	li	a5,1
8000722c:	00f70d63          	beq	a4,a5,80007246 <.L32>
    } else if (config->module == adc_module_adc16) {
80007230:	47b2                	lw	a5,12(sp)
80007232:	0007c703          	lbu	a4,0(a5)
80007236:	4789                	li	a5,2
80007238:	00f71763          	bne	a4,a5,80007246 <.L32>
        adc16_get_channel_default_config(&config->config.adc16_ch);
8000723c:	47b2                	lw	a5,12(sp)
8000723e:	07a1                	addi	a5,a5,8
80007240:	853e                	mv	a0,a5
80007242:	377010ef          	jal	80008db8 <adc16_get_channel_default_config>

80007246 <.L32>:
}
80007246:	0001                	nop
80007248:	40f2                	lw	ra,28(sp)
8000724a:	6105                	addi	sp,sp,32
8000724c:	8082                	ret

Disassembly of section .text.hpm_adc_init:

8000724e <hpm_adc_init>:
{
8000724e:	1101                	addi	sp,sp,-32
80007250:	ce06                	sw	ra,28(sp)
80007252:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007254:	47b2                	lw	a5,12(sp)
80007256:	0007c703          	lbu	a4,0(a5)
8000725a:	4785                	li	a5,1
8000725c:	00f71463          	bne	a4,a5,80007264 <.L34>
        return status_invalid_argument;
80007260:	4789                	li	a5,2
80007262:	a015                	j	80007286 <.L35>

80007264 <.L34>:
    } else if (config->module == adc_module_adc16) {
80007264:	47b2                	lw	a5,12(sp)
80007266:	0007c703          	lbu	a4,0(a5)
8000726a:	4789                	li	a5,2
8000726c:	00f71c63          	bne	a4,a5,80007284 <.L36>
        return adc16_init(config->adc_base.adc16, &config->config.adc16);
80007270:	47b2                	lw	a5,12(sp)
80007272:	43d8                	lw	a4,4(a5)
80007274:	47b2                	lw	a5,12(sp)
80007276:	07a1                	addi	a5,a5,8
80007278:	85be                	mv	a1,a5
8000727a:	853a                	mv	a0,a4
8000727c:	6b5010ef          	jal	80009130 <adc16_init>
80007280:	87aa                	mv	a5,a0
80007282:	a011                	j	80007286 <.L35>

80007284 <.L36>:
        return status_invalid_argument;
80007284:	4789                	li	a5,2

80007286 <.L35>:
}
80007286:	853e                	mv	a0,a5
80007288:	40f2                	lw	ra,28(sp)
8000728a:	6105                	addi	sp,sp,32
8000728c:	8082                	ret

Disassembly of section .text.hpm_adc_channel_init:

8000728e <hpm_adc_channel_init>:
{
8000728e:	1101                	addi	sp,sp,-32
80007290:	ce06                	sw	ra,28(sp)
80007292:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
80007294:	47b2                	lw	a5,12(sp)
80007296:	0007c703          	lbu	a4,0(a5)
8000729a:	4785                	li	a5,1
8000729c:	00f71463          	bne	a4,a5,800072a4 <.L38>
        return status_invalid_argument;
800072a0:	4789                	li	a5,2
800072a2:	a015                	j	800072c6 <.L39>

800072a4 <.L38>:
    } else if (config->module == adc_module_adc16) {
800072a4:	47b2                	lw	a5,12(sp)
800072a6:	0007c703          	lbu	a4,0(a5)
800072aa:	4789                	li	a5,2
800072ac:	00f71c63          	bne	a4,a5,800072c4 <.L40>
        return adc16_init_channel(config->adc_base.adc16, &config->config.adc16_ch);
800072b0:	47b2                	lw	a5,12(sp)
800072b2:	43d8                	lw	a4,4(a5)
800072b4:	47b2                	lw	a5,12(sp)
800072b6:	07a1                	addi	a5,a5,8
800072b8:	85be                	mv	a1,a5
800072ba:	853a                	mv	a0,a4
800072bc:	7bb010ef          	jal	80009276 <adc16_init_channel>
800072c0:	87aa                	mv	a5,a0
800072c2:	a011                	j	800072c6 <.L39>

800072c4 <.L40>:
        return status_invalid_argument;
800072c4:	4789                	li	a5,2

800072c6 <.L39>:
}
800072c6:	853e                	mv	a0,a5
800072c8:	40f2                	lw	ra,28(sp)
800072ca:	6105                	addi	sp,sp,32
800072cc:	8082                	ret

Disassembly of section .text.hpm_adc_set_preempt_config:

800072ce <hpm_adc_set_preempt_config>:
{
800072ce:	1101                	addi	sp,sp,-32
800072d0:	ce06                	sw	ra,28(sp)
800072d2:	c62a                	sw	a0,12(sp)
    if (config->module == adc_module_adc12) {
800072d4:	47b2                	lw	a5,12(sp)
800072d6:	0007c703          	lbu	a4,0(a5)
800072da:	4785                	li	a5,1
800072dc:	00f71463          	bne	a4,a5,800072e4 <.L42>
        return status_invalid_argument;
800072e0:	4789                	li	a5,2
800072e2:	a015                	j	80007306 <.L43>

800072e4 <.L42>:
    } else if (config->module == adc_module_adc16) {
800072e4:	47b2                	lw	a5,12(sp)
800072e6:	0007c703          	lbu	a4,0(a5)
800072ea:	4789                	li	a5,2
800072ec:	00f71c63          	bne	a4,a5,80007304 <.L44>
        return adc16_set_pmt_config(config->adc_base.adc16, &config->config.adc16);
800072f0:	47b2                	lw	a5,12(sp)
800072f2:	43d8                	lw	a4,4(a5)
800072f4:	47b2                	lw	a5,12(sp)
800072f6:	07a1                	addi	a5,a5,8
800072f8:	85be                	mv	a1,a5
800072fa:	853a                	mv	a0,a4
800072fc:	026020ef          	jal	80009322 <adc16_set_pmt_config>
80007300:	87aa                	mv	a5,a0
80007302:	a011                	j	80007306 <.L43>

80007304 <.L44>:
        return status_invalid_argument;
80007304:	4789                	li	a5,2

80007306 <.L43>:
}
80007306:	853e                	mv	a0,a5
80007308:	40f2                	lw	ra,28(sp)
8000730a:	6105                	addi	sp,sp,32
8000730c:	8082                	ret

Disassembly of section .text.hpm_adc_init_pmt_dma:

8000730e <hpm_adc_init_pmt_dma>:
{
8000730e:	1101                	addi	sp,sp,-32
80007310:	ce06                	sw	ra,28(sp)
80007312:	c62a                	sw	a0,12(sp)
80007314:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
80007316:	47b2                	lw	a5,12(sp)
80007318:	0007c703          	lbu	a4,0(a5)
8000731c:	4785                	li	a5,1
8000731e:	00f70e63          	beq	a4,a5,8000733a <.L47>
    } else if (ptr->module == adc_module_adc16) {
80007322:	47b2                	lw	a5,12(sp)
80007324:	0007c703          	lbu	a4,0(a5)
80007328:	4789                	li	a5,2
8000732a:	00f71863          	bne	a4,a5,8000733a <.L47>
        adc16_init_pmt_dma(ptr->adc_base.adc16, addr);
8000732e:	47b2                	lw	a5,12(sp)
80007330:	43dc                	lw	a5,4(a5)
80007332:	45a2                	lw	a1,8(sp)
80007334:	853e                	mv	a0,a5
80007336:	9bdfc0ef          	jal	80003cf2 <adc16_init_pmt_dma>

8000733a <.L47>:
}
8000733a:	0001                	nop
8000733c:	40f2                	lw	ra,28(sp)
8000733e:	6105                	addi	sp,sp,32
80007340:	8082                	ret

Disassembly of section .text.hpm_adc_clear_status_flags:

80007342 <hpm_adc_clear_status_flags>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] mask Mask value for flags to be cleared. Refer to "adc12_irq_event_t". Refer to "adc16_irq_event_t".
 */
static inline void hpm_adc_clear_status_flags(adc_type *ptr, uint32_t mask)
{
80007342:	1101                	addi	sp,sp,-32
80007344:	ce06                	sw	ra,28(sp)
80007346:	c62a                	sw	a0,12(sp)
80007348:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
8000734a:	47b2                	lw	a5,12(sp)
8000734c:	0007c703          	lbu	a4,0(a5)
80007350:	4785                	li	a5,1
80007352:	00f70d63          	beq	a4,a5,8000736c <.L54>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_clear_status_flags(ptr->adc_base.adc12, mask);
#endif
    } else if (ptr->module == adc_module_adc16) {
80007356:	47b2                	lw	a5,12(sp)
80007358:	0007c703          	lbu	a4,0(a5)
8000735c:	4789                	li	a5,2
8000735e:	00f71763          	bne	a4,a5,8000736c <.L54>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_clear_status_flags(ptr->adc_base.adc16, mask);
80007362:	47b2                	lw	a5,12(sp)
80007364:	43dc                	lw	a5,4(a5)
80007366:	45a2                	lw	a1,8(sp)
80007368:	853e                	mv	a0,a5
8000736a:	35a1                	jal	800071b2 <adc16_clear_status_flags>

8000736c <.L54>:
#endif
    }
}
8000736c:	0001                	nop
8000736e:	40f2                	lw	ra,28(sp)
80007370:	6105                	addi	sp,sp,32
80007372:	8082                	ret

Disassembly of section .text.hpm_adc_enable_interrupts:

80007374 <hpm_adc_enable_interrupts>:
 *
 * @param[in] ptr An ADC peripheral base address.
 * @param[in] mask Mask value for interrupt events. Refer to "adc12_irq_event_t".Refer to "adc16_irq_event_t".
 */
static inline void hpm_adc_enable_interrupts(adc_type *ptr, uint32_t mask)
{
80007374:	1101                	addi	sp,sp,-32
80007376:	ce06                	sw	ra,28(sp)
80007378:	c62a                	sw	a0,12(sp)
8000737a:	c42e                	sw	a1,8(sp)
    if (ptr->module == adc_module_adc12) {
8000737c:	47b2                	lw	a5,12(sp)
8000737e:	0007c703          	lbu	a4,0(a5)
80007382:	4785                	li	a5,1
80007384:	00f70d63          	beq	a4,a5,8000739e <.L57>
#ifdef HPMSOC_HAS_HPMSDK_ADC12
        adc12_enable_interrupts(ptr->adc_base.adc12, mask);
#endif
    } else if (ptr->module == adc_module_adc16) {
80007388:	47b2                	lw	a5,12(sp)
8000738a:	0007c703          	lbu	a4,0(a5)
8000738e:	4789                	li	a5,2
80007390:	00f71763          	bne	a4,a5,8000739e <.L57>
#ifdef HPMSOC_HAS_HPMSDK_ADC16
        adc16_enable_interrupts(ptr->adc_base.adc16, mask);
80007394:	47b2                	lw	a5,12(sp)
80007396:	43dc                	lw	a5,4(a5)
80007398:	45a2                	lw	a1,8(sp)
8000739a:	853e                	mv	a0,a5
8000739c:	353d                	jal	800071ca <adc16_enable_interrupts>

8000739e <.L57>:
#endif
    }
}
8000739e:	0001                	nop
800073a0:	40f2                	lw	ra,28(sp)
800073a2:	6105                	addi	sp,sp,32
800073a4:	8082                	ret

Disassembly of section .text.qei_init:

800073a6 <qei_init>:
{
800073a6:	1101                	addi	sp,sp,-32
800073a8:	ce06                	sw	ra,28(sp)
    qeiv2_mode_config_t mode_config = {0};
800073aa:	c002                	sw	zero,0(sp)
800073ac:	c202                	sw	zero,4(sp)
800073ae:	c402                	sw	zero,8(sp)
800073b0:	c602                	sw	zero,12(sp)
    init_qei_trgm_pins();
800073b2:	6b3000ef          	jal	80008264 <init_qei_trgm_pins>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_a, false, qeiv2_filter_mode_delay, true, 100);
800073b6:	06400793          	li	a5,100
800073ba:	4705                	li	a4,1
800073bc:	4695                	li	a3,5
800073be:	4601                	li	a2,0
800073c0:	4581                	li	a1,0
800073c2:	f0400537          	lui	a0,0xf0400
800073c6:	dd4fe0ef          	jal	8000599a <qeiv2_config_filter>
    qeiv2_config_filter(BLDC_MOTOR_QEI_BASE, qeiv2_filter_phase_b, false, qeiv2_filter_mode_delay, true, 100);
800073ca:	06400793          	li	a5,100
800073ce:	4705                	li	a4,1
800073d0:	4695                	li	a3,5
800073d2:	4601                	li	a2,0
800073d4:	4585                	li	a1,1
800073d6:	f0400537          	lui	a0,0xf0400
800073da:	dc0fe0ef          	jal	8000599a <qeiv2_config_filter>
    mode_config.work_mode = qeiv2_work_mode_abz;
800073de:	00010023          	sb	zero,0(sp)
    mode_config.spd_tmr_content_sel = qeiv2_spd_tmr_as_spd_tm;
800073e2:	000100a3          	sb	zero,1(sp)
    mode_config.z_count_inc_mode = qeiv2_z_count_inc_on_phase_count_max;
800073e6:	4785                	li	a5,1
800073e8:	00f10123          	sb	a5,2(sp)
    mode_config.phcnt_max = BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV;
800073ec:	6785                	lui	a5,0x1
800073ee:	fa078793          	addi	a5,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
800073f2:	c23e                	sw	a5,4(sp)
    mode_config.z_cali_enable = false;
800073f4:	00010423          	sb	zero,8(sp)
    mode_config.z_cali_ignore_ab = false;
800073f8:	000104a3          	sb	zero,9(sp)
    mode_config.phcnt_idx = 0;
800073fc:	c602                	sw	zero,12(sp)
    qeiv2_config_mode(BLDC_MOTOR_QEI_BASE, &mode_config);
800073fe:	878a                	mv	a5,sp
80007400:	85be                	mv	a1,a5
80007402:	f0400537          	lui	a0,0xf0400
80007406:	cbefe0ef          	jal	800058c4 <qeiv2_config_mode>
}
8000740a:	0001                	nop
8000740c:	40f2                	lw	ra,28(sp)
8000740e:	6105                	addi	sp,sp,32
80007410:	8082                	ret

Disassembly of section .text.get_motor_angle:

80007412 <get_motor_angle>:
{
80007412:	1101                	addi	sp,sp,-32
80007414:	ce06                	sw	ra,28(sp)
    float theta = 0;
80007416:	c602                	sw	zero,12(sp)
    hpm_mcl_abz_get_theta(BLDC_MOTOR_QEI_BASE, BOARD_BLDC_QEI_FOC_PHASE_COUNT_PER_REV,
80007418:	0078                	addi	a4,sp,12
8000741a:	800037b7          	lui	a5,0x80003
8000741e:	1587a787          	flw	fa5,344(a5) # 80003158 <.LC0>
80007422:	863a                	mv	a2,a4
80007424:	20f78553          	fmv.s	fa0,fa5
80007428:	6785                	lui	a5,0x1
8000742a:	fa078593          	addi	a1,a5,-96 # fa0 <__NOR_CFG_OPTION_segment_size__+0x3a0>
8000742e:	f0400537          	lui	a0,0xf0400
80007432:	e26fe0ef          	jal	80005a58 <hpm_mcl_abz_get_theta>
    return theta;
80007436:	67b2                	flw	fa5,12(sp)
}
80007438:	20f78553          	fmv.s	fa0,fa5
8000743c:	40f2                	lw	ra,28(sp)
8000743e:	6105                	addi	sp,sp,32
80007440:	8082                	ret

Disassembly of section .text.get_current_u:

80007442 <get_current_u>:
    return MCL_GET_ADC_12BIT_VALID_DATA(adc_buff[ADCU_INDEX][BOARD_BLDC_ADC_TRG*4]) - adc_u_midpoint;
80007442:	002007b7          	lui	a5,0x200
80007446:	00078793          	mv	a5,a5
8000744a:	439c                	lw	a5,0(a5)
8000744c:	0047d713          	srli	a4,a5,0x4
80007450:	6785                	lui	a5,0x1
80007452:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80007454:	8f7d                	and	a4,a4,a5
80007456:	002007b7          	lui	a5,0x200
8000745a:	2407a783          	lw	a5,576(a5) # 200240 <adc_u_midpoint>
8000745e:	40f707b3          	sub	a5,a4,a5
}
80007462:	853e                	mv	a0,a5
80007464:	8082                	ret

Disassembly of section .text.PID_Compute:

80007466 <PID_Compute>:
    float last_error;
    float last_output; 
} PID_Controller_t;

float PID_Compute(PID_Controller_t *pid, float target, float current)
{
80007466:	7179                	addi	sp,sp,-48
80007468:	c62a                	sw	a0,12(sp)
8000746a:	e42a                	fsw	fa0,8(sp)
8000746c:	e22e                	fsw	fa1,4(sp)
    float error = target - current;
8000746e:	6722                	flw	fa4,8(sp)
80007470:	6792                	flw	fa5,4(sp)
80007472:	08f777d3          	fsub.s	fa5,fa4,fa5
80007476:	f43e                	fsw	fa5,40(sp)
    float p_out = pid->kp * error;
80007478:	47b2                	lw	a5,12(sp)
8000747a:	639c                	flw	fa5,0(a5)
8000747c:	7722                	flw	fa4,40(sp)
8000747e:	10f777d3          	fmul.s	fa5,fa4,fa5
80007482:	f23e                	fsw	fa5,36(sp)

    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
80007484:	47b2                	lw	a5,12(sp)
80007486:	6fd8                	flw	fa4,28(a5)
80007488:	47b2                	lw	a5,12(sp)
8000748a:	6bdc                	flw	fa5,20(a5)
8000748c:	a0e787d3          	fle.s	a5,fa5,fa4
80007490:	e391                	bnez	a5,80007494 <.L116>
80007492:	a039                	j	800074a0 <.L99>

80007494 <.L116>:
80007494:	77a2                	flw	fa5,40(sp)
80007496:	f0000753          	fmv.w.x	fa4,zero
8000749a:	a0f717d3          	flt.s	a5,fa4,fa5
8000749e:	e395                	bnez	a5,800074c2 <.L101>

800074a0 <.L99>:
                      (pid->last_output <= -pid->output_limit && error < 0);
800074a0:	47b2                	lw	a5,12(sp)
800074a2:	6fd8                	flw	fa4,28(a5)
800074a4:	47b2                	lw	a5,12(sp)
800074a6:	6bdc                	flw	fa5,20(a5)
800074a8:	20f797d3          	fneg.s	fa5,fa5
    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
800074ac:	a0f707d3          	fle.s	a5,fa4,fa5
800074b0:	e391                	bnez	a5,800074b4 <.L117>
800074b2:	a811                	j	800074c6 <.L102>

800074b4 <.L117>:
                      (pid->last_output <= -pid->output_limit && error < 0);
800074b4:	77a2                	flw	fa5,40(sp)
800074b6:	f0000753          	fmv.w.x	fa4,zero
800074ba:	a0e797d3          	flt.s	a5,fa5,fa4
800074be:	e391                	bnez	a5,800074c2 <.L101>
800074c0:	a019                	j	800074c6 <.L102>

800074c2 <.L101>:
    bool is_clamped = (pid->last_output >= pid->output_limit && error > 0) ||
800074c2:	4785                	li	a5,1
800074c4:	a011                	j	800074c8 <.L105>

800074c6 <.L102>:
800074c6:	4781                	li	a5,0

800074c8 <.L105>:
800074c8:	02f101a3          	sb	a5,35(sp)
800074cc:	02314783          	lbu	a5,35(sp)
800074d0:	8b85                	andi	a5,a5,1
800074d2:	02f101a3          	sb	a5,35(sp)
    
    if (!is_clamped) {
800074d6:	02314783          	lbu	a5,35(sp)
800074da:	0017c793          	xori	a5,a5,1
800074de:	0ff7f793          	zext.b	a5,a5
800074e2:	cf81                	beqz	a5,800074fa <.L106>
        pid->integral += (pid->ki * error);
800074e4:	47b2                	lw	a5,12(sp)
800074e6:	67d8                	flw	fa4,12(a5)
800074e8:	47b2                	lw	a5,12(sp)
800074ea:	63d4                	flw	fa3,4(a5)
800074ec:	77a2                	flw	fa5,40(sp)
800074ee:	10f6f7d3          	fmul.s	fa5,fa3,fa5
800074f2:	00f777d3          	fadd.s	fa5,fa4,fa5
800074f6:	47b2                	lw	a5,12(sp)
800074f8:	e7dc                	fsw	fa5,12(a5)

800074fa <.L106>:
    }

    if (pid->integral > pid->integral_limit) pid->integral = pid->integral_limit;
800074fa:	47b2                	lw	a5,12(sp)
800074fc:	67d8                	flw	fa4,12(a5)
800074fe:	47b2                	lw	a5,12(sp)
80007500:	6b9c                	flw	fa5,16(a5)
80007502:	a0e797d3          	flt.s	a5,fa5,fa4
80007506:	e391                	bnez	a5,8000750a <.L118>
80007508:	a029                	j	80007512 <.L107>

8000750a <.L118>:
8000750a:	47b2                	lw	a5,12(sp)
8000750c:	6b9c                	flw	fa5,16(a5)
8000750e:	47b2                	lw	a5,12(sp)
80007510:	e7dc                	fsw	fa5,12(a5)

80007512 <.L107>:
    if (pid->integral < -pid->integral_limit) pid->integral = -pid->integral_limit;
80007512:	47b2                	lw	a5,12(sp)
80007514:	67d8                	flw	fa4,12(a5)
80007516:	47b2                	lw	a5,12(sp)
80007518:	6b9c                	flw	fa5,16(a5)
8000751a:	20f797d3          	fneg.s	fa5,fa5
8000751e:	a0f717d3          	flt.s	a5,fa4,fa5
80007522:	e391                	bnez	a5,80007526 <.L119>
80007524:	a039                	j	80007532 <.L109>

80007526 <.L119>:
80007526:	47b2                	lw	a5,12(sp)
80007528:	6b9c                	flw	fa5,16(a5)
8000752a:	20f797d3          	fneg.s	fa5,fa5
8000752e:	47b2                	lw	a5,12(sp)
80007530:	e7dc                	fsw	fa5,12(a5)

80007532 <.L109>:
    
    float d_out = pid->kd * (error - pid->last_error);
80007532:	47b2                	lw	a5,12(sp)
80007534:	6798                	flw	fa4,8(a5)
80007536:	47b2                	lw	a5,12(sp)
80007538:	6f9c                	flw	fa5,24(a5)
8000753a:	76a2                	flw	fa3,40(sp)
8000753c:	08f6f7d3          	fsub.s	fa5,fa3,fa5
80007540:	10f777d3          	fmul.s	fa5,fa4,fa5
80007544:	ee3e                	fsw	fa5,28(sp)
    pid->last_error = error;
80007546:	47b2                	lw	a5,12(sp)
80007548:	77a2                	flw	fa5,40(sp)
8000754a:	ef9c                	fsw	fa5,24(a5)

    float output = p_out + pid->integral + d_out;
8000754c:	47b2                	lw	a5,12(sp)
8000754e:	67d8                	flw	fa4,12(a5)
80007550:	7792                	flw	fa5,36(sp)
80007552:	00f777d3          	fadd.s	fa5,fa4,fa5
80007556:	6772                	flw	fa4,28(sp)
80007558:	00f777d3          	fadd.s	fa5,fa4,fa5
8000755c:	f63e                	fsw	fa5,44(sp)

    if (output > pid->output_limit)  output = pid->output_limit;
8000755e:	47b2                	lw	a5,12(sp)
80007560:	6bdc                	flw	fa5,20(a5)
80007562:	7732                	flw	fa4,44(sp)
80007564:	a0e797d3          	flt.s	a5,fa5,fa4
80007568:	e391                	bnez	a5,8000756c <.L120>
8000756a:	a021                	j	80007572 <.L111>

8000756c <.L120>:
8000756c:	47b2                	lw	a5,12(sp)
8000756e:	6bdc                	flw	fa5,20(a5)
80007570:	f63e                	fsw	fa5,44(sp)

80007572 <.L111>:
    if (output < -pid->output_limit) output = -pid->output_limit;
80007572:	47b2                	lw	a5,12(sp)
80007574:	6bdc                	flw	fa5,20(a5)
80007576:	20f797d3          	fneg.s	fa5,fa5
8000757a:	7732                	flw	fa4,44(sp)
8000757c:	a0f717d3          	flt.s	a5,fa4,fa5
80007580:	e391                	bnez	a5,80007584 <.L121>
80007582:	a031                	j	8000758e <.L113>

80007584 <.L121>:
80007584:	47b2                	lw	a5,12(sp)
80007586:	6bdc                	flw	fa5,20(a5)
80007588:	20f797d3          	fneg.s	fa5,fa5
8000758c:	f63e                	fsw	fa5,44(sp)

8000758e <.L113>:

    pid->last_output = output;
8000758e:	47b2                	lw	a5,12(sp)
80007590:	77b2                	flw	fa5,44(sp)
80007592:	efdc                	fsw	fa5,28(a5)
    return output;
80007594:	77b2                	flw	fa5,44(sp)
}
80007596:	20f78553          	fmv.s	fa0,fa5
8000759a:	6145                	addi	sp,sp,48
8000759c:	8082                	ret

Disassembly of section .text.main:

8000759e <main>:
        }
    }
}

int main(void)
{
8000759e:	7175                	addi	sp,sp,-144
800075a0:	c706                	sw	ra,140(sp)
800075a2:	c522                	sw	s0,136(sp)
800075a4:	c326                	sw	s1,132(sp)
800075a6:	c14a                	sw	s2,128(sp)
800075a8:	dece                	sw	s3,124(sp)
800075aa:	dcd2                	sw	s4,120(sp)
800075ac:	dad6                	sw	s5,116(sp)
800075ae:	d8da                	sw	s6,112(sp)
800075b0:	d6de                	sw	s7,108(sp)
800075b2:	d4e2                	sw	s8,104(sp)
800075b4:	d2e6                	sw	s9,100(sp)
    board_init();
800075b6:	1f5000ef          	jal	80007faa <board_init>
    init_pwm_pins(MOTOR_PWM); 
800075ba:	f0424537          	lui	a0,0xf0424
800075be:	4b9000ef          	jal	80008276 <init_pwm_pins>
    init_adc_bldc_pins();
800075c2:	27bd                	jal	80007d30 <init_adc_bldc_pins>
    adc_init();
800075c4:	805fc0ef          	jal	80003dc8 <adc_init>
    qei_init();
800075c8:	3bf9                	jal	800073a6 <qei_init>
    
    bdc_pwm_init(20000);
800075ca:	6795                	lui	a5,0x5
800075cc:	e2078513          	addi	a0,a5,-480 # 4e20 <__HEAPSIZE__+0xe20>
800075d0:	9dffc0ef          	jal	80003fae <bdc_pwm_init>
    bdc_set_duty(0.0f);     
800075d4:	f0000553          	fmv.w.x	fa0,zero
800075d8:	c11fc0ef          	jal	800041e8 <bdc_set_duty>
    board_delay_ms(50); 
800075dc:	03200513          	li	a0,50
800075e0:	1e7000ef          	jal	80007fc6 <board_delay_ms>
    
    motor_adc_midpoint();
800075e4:	8e7fc0ef          	jal	80003eca <motor_adc_midpoint>
    float initial_theta = get_motor_angle();// 1. 先读一次当前真实角度
800075e8:	352d                	jal	80007412 <get_motor_angle>
800075ea:	eeaa                	fsw	fa0,92(sp)
    mt_calc.theta_last = initial_theta;
800075ec:	85818793          	addi	a5,gp,-1960 # 1200058 <mt_calc>
800075f0:	67f6                	flw	fa5,92(sp)
800075f2:	e39c                	fsw	fa5,0(a5)
    mt_calc.speed_last = 0.0f;
800075f4:	85818793          	addi	a5,gp,-1960 # 1200058 <mt_calc>
800075f8:	0007a223          	sw	zero,4(a5)
    mt_calc.theta_sigma = 0.0f;
800075fc:	85818793          	addi	a5,gp,-1960 # 1200058 <mt_calc>
80007600:	0007a423          	sw	zero,8(a5)
    mt_calc.ts_sigma = 0.0f;
80007604:	85818793          	addi	a5,gp,-1960 # 1200058 <mt_calc>
80007608:	0007a623          	sw	zero,12(a5)

    speed_pid.integral = 0.0f;
8000760c:	80018793          	addi	a5,gp,-2048 # 1200000 <speed_pid>
80007610:	0007a623          	sw	zero,12(a5)
    speed_pid.last_error = 0.0f;
80007614:	80018793          	addi	a5,gp,-2048 # 1200000 <speed_pid>
80007618:	0007ac23          	sw	zero,24(a5)
    pos_pid.integral = 0.0f;
8000761c:	82018793          	addi	a5,gp,-2016 # 1200020 <pos_pid>
80007620:	0007a623          	sw	zero,12(a5)
    pos_pid.last_error = 0.0f;
80007624:	82018793          	addi	a5,gp,-2016 # 1200020 <pos_pid>
80007628:	0007ac23          	sw	zero,24(a5)
    motor_position_rad = 0.0f; // 初始化上电位置为绝对 0 点
8000762c:	8801a223          	sw	zero,-1916(gp) # 1200084 <motor_position_rad>
80007630:	03a00793          	li	a5,58
80007634:	de3e                	sw	a5,60(sp)
80007636:	4785                	li	a5,1
80007638:	dc3e                	sw	a5,56(sp)
8000763a:	e40007b7          	lui	a5,0xe4000
8000763e:	da3e                	sw	a5,52(sp)
80007640:	57f2                	lw	a5,60(sp)
80007642:	d83e                	sw	a5,48(sp)
80007644:	57e2                	lw	a5,56(sp)
80007646:	d63e                	sw	a5,44(sp)

80007648 <.LBB41>:
            HPM_PLIC_PRIORITY_OFFSET + ((irq-1) << HPM_PLIC_PRIORITY_SHIFT_PER_SOURCE));
80007648:	57c2                	lw	a5,48(sp)
8000764a:	17fd                	addi	a5,a5,-1 # e3ffffff <__FLASH_segment_end__+0x62ffffff>
8000764c:	00279713          	slli	a4,a5,0x2
80007650:	57d2                	lw	a5,52(sp)
80007652:	97ba                	add	a5,a5,a4
80007654:	0791                	addi	a5,a5,4
    volatile uint32_t *priority_ptr = (volatile uint32_t *)(base +
80007656:	d43e                	sw	a5,40(sp)
    *priority_ptr = priority;
80007658:	57a2                	lw	a5,40(sp)
8000765a:	5732                	lw	a4,44(sp)
8000765c:	c398                	sw	a4,0(a5)
}
8000765e:	0001                	nop

80007660 <.LBE43>:
}
80007660:	0001                	nop
80007662:	cc82                	sw	zero,88(sp)
80007664:	03a00793          	li	a5,58
80007668:	cabe                	sw	a5,84(sp)
8000766a:	e40007b7          	lui	a5,0xe4000
8000766e:	c8be                	sw	a5,80(sp)
80007670:	47e6                	lw	a5,88(sp)
80007672:	c6be                	sw	a5,76(sp)
80007674:	47d6                	lw	a5,84(sp)
80007676:	c4be                	sw	a5,72(sp)

80007678 <.LBB45>:
            (target << HPM_PLIC_ENABLE_SHIFT_PER_TARGET) +
80007678:	47b6                	lw	a5,76(sp)
8000767a:	00779713          	slli	a4,a5,0x7
            HPM_PLIC_ENABLE_OFFSET +
8000767e:	47c6                	lw	a5,80(sp)
80007680:	973e                	add	a4,a4,a5
            ((irq >> 5) << 2));
80007682:	47a6                	lw	a5,72(sp)
80007684:	8395                	srli	a5,a5,0x5
80007686:	078a                	slli	a5,a5,0x2
            (target << HPM_PLIC_ENABLE_SHIFT_PER_TARGET) +
80007688:	973e                	add	a4,a4,a5
8000768a:	6789                	lui	a5,0x2
8000768c:	97ba                	add	a5,a5,a4
    volatile uint32_t *current_ptr = (volatile uint32_t *)(base +
8000768e:	c2be                	sw	a5,68(sp)
    uint32_t current = *current_ptr;
80007690:	4796                	lw	a5,68(sp)
80007692:	439c                	lw	a5,0(a5)
80007694:	c0be                	sw	a5,64(sp)
    current = current | (1 << (irq & 0x1F));
80007696:	47a6                	lw	a5,72(sp)
80007698:	8bfd                	andi	a5,a5,31
8000769a:	4705                	li	a4,1
8000769c:	00f717b3          	sll	a5,a4,a5
800076a0:	873e                	mv	a4,a5
800076a2:	4786                	lw	a5,64(sp)
800076a4:	8fd9                	or	a5,a5,a4
800076a6:	c0be                	sw	a5,64(sp)
    *current_ptr = current;
800076a8:	4796                	lw	a5,68(sp)
800076aa:	4706                	lw	a4,64(sp)
800076ac:	c398                	sw	a4,0(a5)
}
800076ae:	0001                	nop

800076b0 <.LBE47>:
}
800076b0:	0001                	nop

800076b2 <.LBE45>:
    
    intc_m_enable_irq_with_priority(BOARD_BLDC_ADC_IRQn, 1);
    target_position_rad = 10.0f * 2.0f * MCL_PI; 
800076b2:	80003737          	lui	a4,0x80003
800076b6:	18c72787          	flw	fa5,396(a4) # 8000318c <.LC13>
800076ba:	86f1a827          	fsw	fa5,-1936(gp) # 1200070 <target_position_rad>

800076be <.L141>:

    while (1) {
        if (motor_fault) 
800076be:	8ac1c783          	lbu	a5,-1876(gp) # 12000ac <motor_fault>
800076c2:	0ff7f793          	zext.b	a5,a5
800076c6:	cb81                	beqz	a5,800076d6 <.L139>
        {
            printf("FAULT: Overcurrent Detected! System Locked.\n");
800076c8:	800037b7          	lui	a5,0x80003
800076cc:	11078513          	addi	a0,a5,272 # 80003110 <.LC14>
800076d0:	af5fe0ef          	jal	800061c4 <printf>
800076d4:	a059                	j	8000775a <.L140>

800076d6 <.L139>:
        } 
        else
        {
            printf("%f, %f, %f, %f,%f,%f\n",motor_position_rad, target_position_rad, motor_speed_rad_s, current_duty,current_v,current_u);                
800076d6:	8841a787          	flw	fa5,-1916(gp) # 1200084 <motor_position_rad>
800076da:	20f78553          	fmv.s	fa0,fa5
800076de:	d4efe0ef          	jal	80005c2c <__extendsfdf2>
800076e2:	8a2a                	mv	s4,a0
800076e4:	8aae                	mv	s5,a1
800076e6:	8701a787          	flw	fa5,-1936(gp) # 1200070 <target_position_rad>
800076ea:	20f78553          	fmv.s	fa0,fa5
800076ee:	d3efe0ef          	jal	80005c2c <__extendsfdf2>
800076f2:	8b2a                	mv	s6,a0
800076f4:	8bae                	mv	s7,a1
800076f6:	87c1a787          	flw	fa5,-1924(gp) # 120007c <motor_speed_rad_s>
800076fa:	20f78553          	fmv.s	fa0,fa5
800076fe:	d2efe0ef          	jal	80005c2c <__extendsfdf2>
80007702:	8c2a                	mv	s8,a0
80007704:	8cae                	mv	s9,a1
80007706:	8981a787          	flw	fa5,-1896(gp) # 1200098 <current_duty>
8000770a:	20f78553          	fmv.s	fa0,fa5
8000770e:	d1efe0ef          	jal	80005c2c <__extendsfdf2>
80007712:	842a                	mv	s0,a0
80007714:	84ae                	mv	s1,a1
80007716:	8901a787          	flw	fa5,-1904(gp) # 1200090 <current_v>
8000771a:	20f78553          	fmv.s	fa0,fa5
8000771e:	d0efe0ef          	jal	80005c2c <__extendsfdf2>
80007722:	892a                	mv	s2,a0
80007724:	89ae                	mv	s3,a1
80007726:	8941a787          	flw	fa5,-1900(gp) # 1200094 <current_u>
8000772a:	20f78553          	fmv.s	fa0,fa5
8000772e:	cfefe0ef          	jal	80005c2c <__extendsfdf2>
80007732:	872a                	mv	a4,a0
80007734:	87ae                	mv	a5,a1
80007736:	c83a                	sw	a4,16(sp)
80007738:	ca3e                	sw	a5,20(sp)
8000773a:	c44a                	sw	s2,8(sp)
8000773c:	c64e                	sw	s3,12(sp)
8000773e:	c022                	sw	s0,0(sp)
80007740:	c226                	sw	s1,4(sp)
80007742:	8862                	mv	a6,s8
80007744:	88e6                	mv	a7,s9
80007746:	875a                	mv	a4,s6
80007748:	87de                	mv	a5,s7
8000774a:	8652                	mv	a2,s4
8000774c:	86d6                	mv	a3,s5
8000774e:	800035b7          	lui	a1,0x80003
80007752:	14058513          	addi	a0,a1,320 # 80003140 <.LC15>
80007756:	a6ffe0ef          	jal	800061c4 <printf>

8000775a <.L140>:
        }            
         board_delay_ms(50);
8000775a:	03200513          	li	a0,50
8000775e:	069000ef          	jal	80007fc6 <board_delay_ms>
        if (motor_fault) 
80007762:	bfb1                	j	800076be <.L141>

Disassembly of section .text.reset_handler:

80007764 <reset_handler>:
        ;
    }
}

__attribute__((weak)) void reset_handler(void)
{
80007764:	1141                	addi	sp,sp,-16
80007766:	c606                	sw	ra,12(sp)
    fencei();
80007768:	0000100f          	fence.i

    /* Call platform specific hardware initialization */
    system_init();
8000776c:	d8bfc0ef          	jal	800044f6 <system_init>

    /* Entry function */
    MAIN_ENTRY();
80007770:	353d                	jal	8000759e <main>
}
80007772:	0001                	nop
80007774:	40b2                	lw	ra,12(sp)
80007776:	0141                	addi	sp,sp,16
80007778:	8082                	ret

Disassembly of section .text._init:

8000777a <_init>:
__attribute__((weak)) void *__dso_handle = (void *) &__dso_handle;
#endif

__attribute__((weak)) void _init(void)
{
}
8000777a:	0001                	nop
8000777c:	8082                	ret

Disassembly of section .text.mchtmr_isr:

8000777e <mchtmr_isr>:
}
8000777e:	0001                	nop
80007780:	8082                	ret

Disassembly of section .text.swi_isr:

80007782 <swi_isr>:
}
80007782:	0001                	nop
80007784:	8082                	ret

Disassembly of section .text.exception_handler:

80007786 <exception_handler>:

__attribute__((weak)) long exception_handler(long cause, long epc)
{
80007786:	1141                	addi	sp,sp,-16
80007788:	c62a                	sw	a0,12(sp)
8000778a:	c42e                	sw	a1,8(sp)
    switch (cause) {
8000778c:	4732                	lw	a4,12(sp)
8000778e:	47bd                	li	a5,15
80007790:	00e7ec63          	bltu	a5,a4,800077a8 <.L23>
80007794:	47b2                	lw	a5,12(sp)
80007796:	00279713          	slli	a4,a5,0x2
8000779a:	800037b7          	lui	a5,0x80003
8000779e:	19078793          	addi	a5,a5,400 # 80003190 <.L7>
800077a2:	97ba                	add	a5,a5,a4
800077a4:	439c                	lw	a5,0(a5)
800077a6:	8782                	jr	a5

800077a8 <.L23>:
    case MCAUSE_LOAD_PAGE_FAULT:
        break;
    case MCAUSE_STORE_AMO_PAGE_FAULT:
        break;
    default:
        break;
800077a8:	0001                	nop
    }
    /* Unhandled Trap */
    return epc;
800077aa:	47a2                	lw	a5,8(sp)
}
800077ac:	853e                	mv	a0,a5
800077ae:	0141                	addi	sp,sp,16
800077b0:	8082                	ret

Disassembly of section .text.enable_plic_feature:

800077b2 <enable_plic_feature>:
{
800077b2:	1141                	addi	sp,sp,-16
    uint32_t plic_feature = 0;
800077b4:	c602                	sw	zero,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_VECTORED_MODE;
800077b6:	47b2                	lw	a5,12(sp)
800077b8:	0027e793          	ori	a5,a5,2
800077bc:	c63e                	sw	a5,12(sp)
    plic_feature |= HPM_PLIC_FEATURE_PREEMPTIVE_PRIORITY_IRQ;
800077be:	47b2                	lw	a5,12(sp)
800077c0:	0017e793          	ori	a5,a5,1
800077c4:	c63e                	sw	a5,12(sp)
800077c6:	e40007b7          	lui	a5,0xe4000
800077ca:	c43e                	sw	a5,8(sp)
800077cc:	47b2                	lw	a5,12(sp)
800077ce:	c23e                	sw	a5,4(sp)

800077d0 <.LBB14>:
    *(volatile uint32_t *)(base + HPM_PLIC_FEATURE_OFFSET) = feature;
800077d0:	47a2                	lw	a5,8(sp)
800077d2:	4712                	lw	a4,4(sp)
800077d4:	c398                	sw	a4,0(a5)
}
800077d6:	0001                	nop

800077d8 <.LBE14>:
}
800077d8:	0001                	nop
800077da:	0141                	addi	sp,sp,16
800077dc:	8082                	ret

Disassembly of section .text.sysctl_clock_target_is_busy:

800077de <sysctl_clock_target_is_busy>:
 * @param[in] ptr SYSCTL_Type base address
 * @param[in] clock target clock
 * @return true if target clock is busy
 */
static inline bool sysctl_clock_target_is_busy(SYSCTL_Type *ptr, uint32_t clock)
{
800077de:	1141                	addi	sp,sp,-16
800077e0:	c62a                	sw	a0,12(sp)
800077e2:	c42e                	sw	a1,8(sp)
    return ptr->CLOCK[clock] & SYSCTL_CLOCK_LOC_BUSY_MASK;
800077e4:	4732                	lw	a4,12(sp)
800077e6:	47a2                	lw	a5,8(sp)
800077e8:	60078793          	addi	a5,a5,1536 # e4000600 <__FLASH_segment_end__+0x63000600>
800077ec:	078a                	slli	a5,a5,0x2
800077ee:	97ba                	add	a5,a5,a4
800077f0:	4398                	lw	a4,0(a5)
800077f2:	400007b7          	lui	a5,0x40000
800077f6:	8ff9                	and	a5,a5,a4
800077f8:	00f037b3          	snez	a5,a5
800077fc:	0ff7f793          	zext.b	a5,a5
}
80007800:	853e                	mv	a0,a5
80007802:	0141                	addi	sp,sp,16
80007804:	8082                	ret

Disassembly of section .text.sysctl_enable_group_resource:

80007806 <sysctl_enable_group_resource>:
{
80007806:	7179                	addi	sp,sp,-48
80007808:	d606                	sw	ra,44(sp)
8000780a:	c62a                	sw	a0,12(sp)
8000780c:	87ae                	mv	a5,a1
8000780e:	8736                	mv	a4,a3
80007810:	00f105a3          	sb	a5,11(sp)
80007814:	87b2                	mv	a5,a2
80007816:	00f11423          	sh	a5,8(sp)
8000781a:	87ba                	mv	a5,a4
8000781c:	00f10523          	sb	a5,10(sp)
    if (linkable_resource < sysctl_resource_linkable_start) {
80007820:	00815703          	lhu	a4,8(sp)
80007824:	0ff00793          	li	a5,255
80007828:	00e7e463          	bltu	a5,a4,80007830 <.L59>
        return status_invalid_argument;
8000782c:	4789                	li	a5,2
8000782e:	a8e5                	j	80007926 <.L60>

80007830 <.L59>:
    index = (linkable_resource - sysctl_resource_linkable_start) / 32;
80007830:	00815783          	lhu	a5,8(sp)
80007834:	f0078793          	addi	a5,a5,-256 # 3fffff00 <_extram_size+0x3dffff00>
80007838:	41f7d713          	srai	a4,a5,0x1f
8000783c:	8b7d                	andi	a4,a4,31
8000783e:	97ba                	add	a5,a5,a4
80007840:	8795                	srai	a5,a5,0x5
80007842:	ce3e                	sw	a5,28(sp)
    offset = (linkable_resource - sysctl_resource_linkable_start) % 32;
80007844:	00815783          	lhu	a5,8(sp)
80007848:	f0078713          	addi	a4,a5,-256
8000784c:	41f75793          	srai	a5,a4,0x1f
80007850:	83ed                	srli	a5,a5,0x1b
80007852:	973e                	add	a4,a4,a5
80007854:	8b7d                	andi	a4,a4,31
80007856:	40f707b3          	sub	a5,a4,a5
8000785a:	cc3e                	sw	a5,24(sp)
    switch (group) {
8000785c:	00b14783          	lbu	a5,11(sp)
80007860:	c789                	beqz	a5,8000786a <.L61>
80007862:	4705                	li	a4,1
80007864:	04e78f63          	beq	a5,a4,800078c2 <.L62>
80007868:	a84d                	j	8000791a <.L73>

8000786a <.L61>:
        ptr->GROUP0[index].VALUE = (ptr->GROUP0[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
8000786a:	4732                	lw	a4,12(sp)
8000786c:	47f2                	lw	a5,28(sp)
8000786e:	08078793          	addi	a5,a5,128
80007872:	0792                	slli	a5,a5,0x4
80007874:	97ba                	add	a5,a5,a4
80007876:	4398                	lw	a4,0(a5)
80007878:	47e2                	lw	a5,24(sp)
8000787a:	4685                	li	a3,1
8000787c:	00f697b3          	sll	a5,a3,a5
80007880:	fff7c793          	not	a5,a5
80007884:	8f7d                	and	a4,a4,a5
80007886:	00a14783          	lbu	a5,10(sp)
8000788a:	c791                	beqz	a5,80007896 <.L64>
8000788c:	47e2                	lw	a5,24(sp)
8000788e:	4685                	li	a3,1
80007890:	00f697b3          	sll	a5,a3,a5
80007894:	a011                	j	80007898 <.L65>

80007896 <.L64>:
80007896:	4781                	li	a5,0

80007898 <.L65>:
80007898:	8f5d                	or	a4,a4,a5
8000789a:	46b2                	lw	a3,12(sp)
8000789c:	47f2                	lw	a5,28(sp)
8000789e:	08078793          	addi	a5,a5,128
800078a2:	0792                	slli	a5,a5,0x4
800078a4:	97b6                	add	a5,a5,a3
800078a6:	c398                	sw	a4,0(a5)
        if (enable) {
800078a8:	00a14783          	lbu	a5,10(sp)
800078ac:	cbad                	beqz	a5,8000791e <.L74>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
800078ae:	0001                	nop

800078b0 <.L67>:
800078b0:	00815783          	lhu	a5,8(sp)
800078b4:	85be                	mv	a1,a5
800078b6:	4532                	lw	a0,12(sp)
800078b8:	c95fc0ef          	jal	8000454c <sysctl_resource_target_is_busy>
800078bc:	87aa                	mv	a5,a0
800078be:	fbed                	bnez	a5,800078b0 <.L67>
        break;
800078c0:	a8b9                	j	8000791e <.L74>

800078c2 <.L62>:
        ptr->GROUP1[index].VALUE = (ptr->GROUP1[index].VALUE & ~(1UL << offset)) | (enable ? (1UL << offset) : 0);
800078c2:	4732                	lw	a4,12(sp)
800078c4:	47f2                	lw	a5,28(sp)
800078c6:	08478793          	addi	a5,a5,132
800078ca:	0792                	slli	a5,a5,0x4
800078cc:	97ba                	add	a5,a5,a4
800078ce:	4398                	lw	a4,0(a5)
800078d0:	47e2                	lw	a5,24(sp)
800078d2:	4685                	li	a3,1
800078d4:	00f697b3          	sll	a5,a3,a5
800078d8:	fff7c793          	not	a5,a5
800078dc:	8f7d                	and	a4,a4,a5
800078de:	00a14783          	lbu	a5,10(sp)
800078e2:	c791                	beqz	a5,800078ee <.L69>
800078e4:	47e2                	lw	a5,24(sp)
800078e6:	4685                	li	a3,1
800078e8:	00f697b3          	sll	a5,a3,a5
800078ec:	a011                	j	800078f0 <.L70>

800078ee <.L69>:
800078ee:	4781                	li	a5,0

800078f0 <.L70>:
800078f0:	8f5d                	or	a4,a4,a5
800078f2:	46b2                	lw	a3,12(sp)
800078f4:	47f2                	lw	a5,28(sp)
800078f6:	08478793          	addi	a5,a5,132
800078fa:	0792                	slli	a5,a5,0x4
800078fc:	97b6                	add	a5,a5,a3
800078fe:	c398                	sw	a4,0(a5)
        if (enable) {
80007900:	00a14783          	lbu	a5,10(sp)
80007904:	cf99                	beqz	a5,80007922 <.L75>
            while (sysctl_resource_target_is_busy(ptr, linkable_resource)) {
80007906:	0001                	nop

80007908 <.L72>:
80007908:	00815783          	lhu	a5,8(sp)
8000790c:	85be                	mv	a1,a5
8000790e:	4532                	lw	a0,12(sp)
80007910:	c3dfc0ef          	jal	8000454c <sysctl_resource_target_is_busy>
80007914:	87aa                	mv	a5,a0
80007916:	fbed                	bnez	a5,80007908 <.L72>
        break;
80007918:	a029                	j	80007922 <.L75>

8000791a <.L73>:
        return status_invalid_argument;
8000791a:	4789                	li	a5,2
8000791c:	a029                	j	80007926 <.L60>

8000791e <.L74>:
        break;
8000791e:	0001                	nop
80007920:	a011                	j	80007924 <.L68>

80007922 <.L75>:
        break;
80007922:	0001                	nop

80007924 <.L68>:
    return status_success;
80007924:	4781                	li	a5,0

80007926 <.L60>:
}
80007926:	853e                	mv	a0,a5
80007928:	50b2                	lw	ra,44(sp)
8000792a:	6145                	addi	sp,sp,48
8000792c:	8082                	ret

Disassembly of section .text.clock_get_frequency:

8000792e <clock_get_frequency>:
{
8000792e:	7179                	addi	sp,sp,-48
80007930:	d606                	sw	ra,44(sp)
80007932:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80007934:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80007936:	47b2                	lw	a5,12(sp)
80007938:	83a1                	srli	a5,a5,0x8
8000793a:	0ff7f793          	zext.b	a5,a5
8000793e:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
80007940:	47b2                	lw	a5,12(sp)
80007942:	0ff7f793          	zext.b	a5,a5
80007946:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
80007948:	4762                	lw	a4,24(sp)
8000794a:	47b5                	li	a5,13
8000794c:	0ae7e563          	bltu	a5,a4,800079f6 <.L16>
80007950:	47e2                	lw	a5,24(sp)
80007952:	00279713          	slli	a4,a5,0x2
80007956:	800037b7          	lui	a5,0x80003
8000795a:	1e078793          	addi	a5,a5,480 # 800031e0 <.L18>
8000795e:	97ba                	add	a5,a5,a4
80007960:	439c                	lw	a5,0(a5)
80007962:	8782                	jr	a5

80007964 <.L31>:
        clk_freq = get_frequency_for_ip_in_common_group((clock_node_t) node_or_instance);
80007964:	47d2                	lw	a5,20(sp)
80007966:	0ff7f793          	zext.b	a5,a5
8000796a:	853e                	mv	a0,a5
8000796c:	dcbfc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
80007970:	ce2a                	sw	a0,28(sp)
        break;
80007972:	a061                	j	800079fa <.L32>

80007974 <.L30>:
        clk_freq = get_frequency_for_adc(node_or_instance);
80007974:	4552                	lw	a0,20(sp)
80007976:	2079                	jal	80007a04 <.LFE150>
80007978:	ce2a                	sw	a0,28(sp)
        break;
8000797a:	a041                	j	800079fa <.L32>

8000797c <.L29>:
        clk_freq = get_frequency_for_i2s(node_or_instance);
8000797c:	4552                	lw	a0,20(sp)
8000797e:	e25fc0ef          	jal	800047a2 <get_frequency_for_i2s>
80007982:	ce2a                	sw	a0,28(sp)
        break;
80007984:	a89d                	j	800079fa <.L32>

80007986 <.L28>:
        clk_freq = get_frequency_for_ewdg(node_or_instance);
80007986:	4552                	lw	a0,20(sp)
80007988:	2a01                	jal	80007a98 <get_frequency_for_ewdg>
8000798a:	ce2a                	sw	a0,28(sp)
        break;
8000798c:	a0bd                	j	800079fa <.L32>

8000798e <.L21>:
        clk_freq = get_frequency_for_pewdg();
8000798e:	2289                	jal	80007ad0 <get_frequency_for_pewdg>
80007990:	ce2a                	sw	a0,28(sp)
        break;
80007992:	a0a5                	j	800079fa <.L32>

80007994 <.L22>:
        clk_freq = FREQ_PRESET1_OSC0_CLK0;
80007994:	016e37b7          	lui	a5,0x16e3
80007998:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
8000799c:	ce3e                	sw	a5,28(sp)
        break;
8000799e:	a8b1                	j	800079fa <.L32>

800079a0 <.L27>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
800079a0:	4511                	li	a0,4
800079a2:	d95fc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079a6:	ce2a                	sw	a0,28(sp)
        break;
800079a8:	a889                	j	800079fa <.L32>

800079aa <.L26>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axif);
800079aa:	4515                	li	a0,5
800079ac:	d8bfc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079b0:	ce2a                	sw	a0,28(sp)
        break;
800079b2:	a0a1                	j	800079fa <.L32>

800079b4 <.L25>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axis);
800079b4:	4519                	li	a0,6
800079b6:	d81fc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079ba:	ce2a                	sw	a0,28(sp)
        break;
800079bc:	a83d                	j	800079fa <.L32>

800079be <.L24>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axic);
800079be:	451d                	li	a0,7
800079c0:	d77fc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079c4:	ce2a                	sw	a0,28(sp)
        break;
800079c6:	a815                	j	800079fa <.L32>

800079c8 <.L23>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_axin);
800079c8:	4521                	li	a0,8
800079ca:	d6dfc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079ce:	ce2a                	sw	a0,28(sp)
        break;
800079d0:	a02d                	j	800079fa <.L32>

800079d2 <.L20>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu0);
800079d2:	4501                	li	a0,0
800079d4:	d63fc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079d8:	ce2a                	sw	a0,28(sp)
        break;
800079da:	a005                	j	800079fa <.L32>

800079dc <.L19>:
        clk_freq = get_frequency_for_ip_in_common_group(clock_node_cpu1);
800079dc:	4509                	li	a0,2
800079de:	d59fc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
800079e2:	ce2a                	sw	a0,28(sp)
        break;
800079e4:	a819                	j	800079fa <.L32>

800079e6 <.L17>:
        clk_freq = get_frequency_for_source((clock_source_t) node_or_instance);
800079e6:	47d2                	lw	a5,20(sp)
800079e8:	0ff7f793          	zext.b	a5,a5
800079ec:	853e                	mv	a0,a5
800079ee:	c97fc0ef          	jal	80004684 <get_frequency_for_source>
800079f2:	ce2a                	sw	a0,28(sp)
        break;
800079f4:	a019                	j	800079fa <.L32>

800079f6 <.L16>:
        clk_freq = 0UL;
800079f6:	ce02                	sw	zero,28(sp)
        break;
800079f8:	0001                	nop

800079fa <.L32>:
    return clk_freq;
800079fa:	47f2                	lw	a5,28(sp)
}
800079fc:	853e                	mv	a0,a5
800079fe:	50b2                	lw	ra,44(sp)
80007a00:	6145                	addi	sp,sp,48
80007a02:	8082                	ret

Disassembly of section .text.get_frequency_for_adc:

80007a04 <get_frequency_for_adc>:
{
80007a04:	7179                	addi	sp,sp,-48
80007a06:	d606                	sw	ra,44(sp)
80007a08:	c62a                	sw	a0,12(sp)
    uint32_t clk_freq = 0UL;
80007a0a:	ce02                	sw	zero,28(sp)
    bool is_mux_valid = false;
80007a0c:	00010da3          	sb	zero,27(sp)
    clock_node_t node = clock_node_end;
80007a10:	04f00793          	li	a5,79
80007a14:	00f10d23          	sb	a5,26(sp)
    if (instance < ADC_INSTANCE_NUM) {
80007a18:	4732                	lw	a4,12(sp)
80007a1a:	478d                	li	a5,3
80007a1c:	02e7ee63          	bltu	a5,a4,80007a58 <.L51>

80007a20 <.LBB7>:
        uint32_t mux_in_reg = SYSCTL_ADCCLK_MUX_GET(HPM_SYSCTL->ADCCLK[instance]);
80007a20:	f4000737          	lui	a4,0xf4000
80007a24:	47b2                	lw	a5,12(sp)
80007a26:	70078793          	addi	a5,a5,1792
80007a2a:	078a                	slli	a5,a5,0x2
80007a2c:	97ba                	add	a5,a5,a4
80007a2e:	439c                	lw	a5,0(a5)
80007a30:	83a1                	srli	a5,a5,0x8
80007a32:	8b85                	andi	a5,a5,1
80007a34:	ca3e                	sw	a5,20(sp)
        if (mux_in_reg < ARRAY_SIZE(s_adc_clk_mux_node)) {
80007a36:	4752                	lw	a4,20(sp)
80007a38:	4785                	li	a5,1
80007a3a:	00e7ef63          	bltu	a5,a4,80007a58 <.L51>
            node = s_adc_clk_mux_node[mux_in_reg];
80007a3e:	800037b7          	lui	a5,0x80003
80007a42:	50878713          	addi	a4,a5,1288 # 80003508 <s_adc_clk_mux_node>
80007a46:	47d2                	lw	a5,20(sp)
80007a48:	97ba                	add	a5,a5,a4
80007a4a:	0007c783          	lbu	a5,0(a5)
80007a4e:	00f10d23          	sb	a5,26(sp)
            is_mux_valid = true;
80007a52:	4785                	li	a5,1
80007a54:	00f10da3          	sb	a5,27(sp)

80007a58 <.L51>:
    if (is_mux_valid) {
80007a58:	01b14783          	lbu	a5,27(sp)
80007a5c:	cb8d                	beqz	a5,80007a8e <.L52>
        if (node == clock_node_ahb0) {
80007a5e:	01a14703          	lbu	a4,26(sp)
80007a62:	4791                	li	a5,4
80007a64:	00f71763          	bne	a4,a5,80007a72 <.L53>
            clk_freq = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007a68:	4511                	li	a0,4
80007a6a:	ccdfc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
80007a6e:	ce2a                	sw	a0,28(sp)
80007a70:	a839                	j	80007a8e <.L52>

80007a72 <.L53>:
            node += instance;
80007a72:	47b2                	lw	a5,12(sp)
80007a74:	0ff7f793          	zext.b	a5,a5
80007a78:	01a14703          	lbu	a4,26(sp)
80007a7c:	97ba                	add	a5,a5,a4
80007a7e:	00f10d23          	sb	a5,26(sp)
            clk_freq = get_frequency_for_ip_in_common_group(node);
80007a82:	01a14783          	lbu	a5,26(sp)
80007a86:	853e                	mv	a0,a5
80007a88:	caffc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
80007a8c:	ce2a                	sw	a0,28(sp)

80007a8e <.L52>:
    return clk_freq;
80007a8e:	47f2                	lw	a5,28(sp)
}
80007a90:	853e                	mv	a0,a5
80007a92:	50b2                	lw	ra,44(sp)
80007a94:	6145                	addi	sp,sp,48
80007a96:	8082                	ret

Disassembly of section .text.get_frequency_for_ewdg:

80007a98 <get_frequency_for_ewdg>:
{
80007a98:	7179                	addi	sp,sp,-48
80007a9a:	d606                	sw	ra,44(sp)
80007a9c:	c62a                	sw	a0,12(sp)
    if (EWDG_CTRL0_CLK_SEL_GET(s_wdgs[instance]->CTRL0) == 0) {
80007a9e:	800037b7          	lui	a5,0x80003
80007aa2:	1d078713          	addi	a4,a5,464 # 800031d0 <s_wdgs>
80007aa6:	47b2                	lw	a5,12(sp)
80007aa8:	078a                	slli	a5,a5,0x2
80007aaa:	97ba                	add	a5,a5,a4
80007aac:	439c                	lw	a5,0(a5)
80007aae:	4398                	lw	a4,0(a5)
80007ab0:	200007b7          	lui	a5,0x20000
80007ab4:	8ff9                	and	a5,a5,a4
80007ab6:	e791                	bnez	a5,80007ac2 <.L62>
        freq_in_hz = get_frequency_for_ip_in_common_group(clock_node_ahb0);
80007ab8:	4511                	li	a0,4
80007aba:	c7dfc0ef          	jal	80004736 <get_frequency_for_ip_in_common_group>
80007abe:	ce2a                	sw	a0,28(sp)
80007ac0:	a019                	j	80007ac6 <.L63>

80007ac2 <.L62>:
        freq_in_hz = FREQ_32KHz;
80007ac2:	67a1                	lui	a5,0x8
80007ac4:	ce3e                	sw	a5,28(sp)

80007ac6 <.L63>:
    return freq_in_hz;
80007ac6:	47f2                	lw	a5,28(sp)
}
80007ac8:	853e                	mv	a0,a5
80007aca:	50b2                	lw	ra,44(sp)
80007acc:	6145                	addi	sp,sp,48
80007ace:	8082                	ret

Disassembly of section .text.get_frequency_for_pewdg:

80007ad0 <get_frequency_for_pewdg>:
{
80007ad0:	1141                	addi	sp,sp,-16
    if (EWDG_CTRL0_CLK_SEL_GET(HPM_PEWDG->CTRL0) == 0) {
80007ad2:	f41287b7          	lui	a5,0xf4128
80007ad6:	4398                	lw	a4,0(a5)
80007ad8:	200007b7          	lui	a5,0x20000
80007adc:	8ff9                	and	a5,a5,a4
80007ade:	e799                	bnez	a5,80007aec <.L66>
        freq_in_hz = FREQ_PRESET1_OSC0_CLK0;
80007ae0:	016e37b7          	lui	a5,0x16e3
80007ae4:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80007ae8:	c63e                	sw	a5,12(sp)
80007aea:	a019                	j	80007af0 <.L67>

80007aec <.L66>:
        freq_in_hz = FREQ_32KHz;
80007aec:	67a1                	lui	a5,0x8
80007aee:	c63e                	sw	a5,12(sp)

80007af0 <.L67>:
    return freq_in_hz;
80007af0:	47b2                	lw	a5,12(sp)
}
80007af2:	853e                	mv	a0,a5
80007af4:	0141                	addi	sp,sp,16
80007af6:	8082                	ret

Disassembly of section .text.clock_set_source_divider:

80007af8 <clock_set_source_divider>:
{
80007af8:	7179                	addi	sp,sp,-48
80007afa:	d606                	sw	ra,44(sp)
80007afc:	c62a                	sw	a0,12(sp)
80007afe:	87ae                	mv	a5,a1
80007b00:	c232                	sw	a2,4(sp)
80007b02:	00f105a3          	sb	a5,11(sp)
    hpm_stat_t status = status_success;
80007b06:	ce02                	sw	zero,28(sp)
    uint32_t clk_src_type = GET_CLK_SRC_GROUP_FROM_NAME(clock_name);
80007b08:	47b2                	lw	a5,12(sp)
80007b0a:	83a1                	srli	a5,a5,0x8
80007b0c:	0ff7f793          	zext.b	a5,a5
80007b10:	cc3e                	sw	a5,24(sp)
    uint32_t node_or_instance = GET_CLK_NODE_FROM_NAME(clock_name);
80007b12:	47b2                	lw	a5,12(sp)
80007b14:	0ff7f793          	zext.b	a5,a5
80007b18:	ca3e                	sw	a5,20(sp)
    switch (clk_src_type) {
80007b1a:	4762                	lw	a4,24(sp)
80007b1c:	47b5                	li	a5,13
80007b1e:	0ae7e763          	bltu	a5,a4,80007bcc <.L129>
80007b22:	47e2                	lw	a5,24(sp)
80007b24:	00279713          	slli	a4,a5,0x2
80007b28:	800037b7          	lui	a5,0x80003
80007b2c:	23878793          	addi	a5,a5,568 # 80003238 <.L131>
80007b30:	97ba                	add	a5,a5,a4
80007b32:	439c                	lw	a5,0(a5)
80007b34:	8782                	jr	a5

80007b36 <.L140>:
        if ((div < 1U) || (div > 256U)) {
80007b36:	4792                	lw	a5,4(sp)
80007b38:	c791                	beqz	a5,80007b44 <.L141>
80007b3a:	4712                	lw	a4,4(sp)
80007b3c:	10000793          	li	a5,256
80007b40:	00e7f763          	bgeu	a5,a4,80007b4e <.L142>

80007b44 <.L141>:
            status = status_clk_div_invalid;
80007b44:	6795                	lui	a5,0x5
80007b46:	5f078793          	addi	a5,a5,1520 # 55f0 <__HEAPSIZE__+0x15f0>
80007b4a:	ce3e                	sw	a5,28(sp)
        break;
80007b4c:	a069                	j	80007bd6 <.L144>

80007b4e <.L142>:
            clock_source_t source = GET_CLOCK_SOURCE_FROM_CLK_SRC(src);
80007b4e:	00b14783          	lbu	a5,11(sp)
80007b52:	8bbd                	andi	a5,a5,15
80007b54:	00f109a3          	sb	a5,19(sp)
            sysctl_config_clock(HPM_SYSCTL, (clock_node_t) node_or_instance, source, div);
80007b58:	47d2                	lw	a5,20(sp)
80007b5a:	0ff7f793          	zext.b	a5,a5
80007b5e:	01314703          	lbu	a4,19(sp)
80007b62:	4692                	lw	a3,4(sp)
80007b64:	863a                	mv	a2,a4
80007b66:	85be                	mv	a1,a5
80007b68:	f4000537          	lui	a0,0xf4000
80007b6c:	a0bfc0ef          	jal	80004576 <sysctl_config_clock>

80007b70 <.LBE12>:
        break;
80007b70:	a09d                	j	80007bd6 <.L144>

80007b72 <.L130>:
        status = status_clk_operation_unsupported;
80007b72:	6795                	lui	a5,0x5
80007b74:	5f378793          	addi	a5,a5,1523 # 55f3 <__HEAPSIZE__+0x15f3>
80007b78:	ce3e                	sw	a5,28(sp)
        break;
80007b7a:	a8b1                	j	80007bd6 <.L144>

80007b7c <.L134>:
        status = status_clk_fixed;
80007b7c:	6795                	lui	a5,0x5
80007b7e:	5fb78793          	addi	a5,a5,1531 # 55fb <__HEAPSIZE__+0x15fb>
80007b82:	ce3e                	sw	a5,28(sp)
        break;
80007b84:	a889                	j	80007bd6 <.L144>

80007b86 <.L139>:
        status = status_clk_shared_ahb;
80007b86:	6795                	lui	a5,0x5
80007b88:	5f478793          	addi	a5,a5,1524 # 55f4 <__HEAPSIZE__+0x15f4>
80007b8c:	ce3e                	sw	a5,28(sp)
        break;
80007b8e:	a0a1                	j	80007bd6 <.L144>

80007b90 <.L138>:
        status = status_clk_shared_axif;
80007b90:	6795                	lui	a5,0x5
80007b92:	5f578793          	addi	a5,a5,1525 # 55f5 <__HEAPSIZE__+0x15f5>
80007b96:	ce3e                	sw	a5,28(sp)
        break;
80007b98:	a83d                	j	80007bd6 <.L144>

80007b9a <.L137>:
        status = status_clk_shared_axis;
80007b9a:	6795                	lui	a5,0x5
80007b9c:	5f678793          	addi	a5,a5,1526 # 55f6 <__HEAPSIZE__+0x15f6>
80007ba0:	ce3e                	sw	a5,28(sp)
        break;
80007ba2:	a815                	j	80007bd6 <.L144>

80007ba4 <.L136>:
        status = status_clk_shared_axic;
80007ba4:	6795                	lui	a5,0x5
80007ba6:	5f778793          	addi	a5,a5,1527 # 55f7 <__HEAPSIZE__+0x15f7>
80007baa:	ce3e                	sw	a5,28(sp)
        break;
80007bac:	a02d                	j	80007bd6 <.L144>

80007bae <.L135>:
        status = status_clk_shared_axin;
80007bae:	6795                	lui	a5,0x5
80007bb0:	5f878793          	addi	a5,a5,1528 # 55f8 <__HEAPSIZE__+0x15f8>
80007bb4:	ce3e                	sw	a5,28(sp)
        break;
80007bb6:	a005                	j	80007bd6 <.L144>

80007bb8 <.L133>:
        status = status_clk_shared_cpu0;
80007bb8:	6795                	lui	a5,0x5
80007bba:	5f978793          	addi	a5,a5,1529 # 55f9 <__HEAPSIZE__+0x15f9>
80007bbe:	ce3e                	sw	a5,28(sp)
        break;
80007bc0:	a819                	j	80007bd6 <.L144>

80007bc2 <.L132>:
        status = status_clk_shared_cpu1;
80007bc2:	6795                	lui	a5,0x5
80007bc4:	5fa78793          	addi	a5,a5,1530 # 55fa <__HEAPSIZE__+0x15fa>
80007bc8:	ce3e                	sw	a5,28(sp)
        break;
80007bca:	a031                	j	80007bd6 <.L144>

80007bcc <.L129>:
        status = status_clk_src_invalid;
80007bcc:	6795                	lui	a5,0x5
80007bce:	5f178793          	addi	a5,a5,1521 # 55f1 <__HEAPSIZE__+0x15f1>
80007bd2:	ce3e                	sw	a5,28(sp)
        break;
80007bd4:	0001                	nop

80007bd6 <.L144>:
    return status;
80007bd6:	47f2                	lw	a5,28(sp)
}
80007bd8:	853e                	mv	a0,a5
80007bda:	50b2                	lw	ra,44(sp)
80007bdc:	6145                	addi	sp,sp,48
80007bde:	8082                	ret

Disassembly of section .text.clock_connect_group_to_cpu:

80007be0 <clock_connect_group_to_cpu>:
{
80007be0:	1141                	addi	sp,sp,-16
80007be2:	c62a                	sw	a0,12(sp)
80007be4:	c42e                	sw	a1,8(sp)
    if (cpu < 2U) {
80007be6:	4722                	lw	a4,8(sp)
80007be8:	4785                	li	a5,1
80007bea:	00e7ee63          	bltu	a5,a4,80007c06 <.L164>
        HPM_SYSCTL->AFFILIATE[cpu].SET = (1UL << group);
80007bee:	f40006b7          	lui	a3,0xf4000
80007bf2:	47b2                	lw	a5,12(sp)
80007bf4:	4705                	li	a4,1
80007bf6:	00f71733          	sll	a4,a4,a5
80007bfa:	47a2                	lw	a5,8(sp)
80007bfc:	09078793          	addi	a5,a5,144
80007c00:	0792                	slli	a5,a5,0x4
80007c02:	97b6                	add	a5,a5,a3
80007c04:	c3d8                	sw	a4,4(a5)

80007c06 <.L164>:
}
80007c06:	0001                	nop
80007c08:	0141                	addi	sp,sp,16
80007c0a:	8082                	ret

Disassembly of section .text.clock_get_core_clock_ticks_per_ms:

80007c0c <clock_get_core_clock_ticks_per_ms>:
{
80007c0c:	1141                	addi	sp,sp,-16
80007c0e:	c606                	sw	ra,12(sp)
    if (hpm_core_clock == 0U) {
80007c10:	8881a783          	lw	a5,-1912(gp) # 1200088 <hpm_core_clock>
80007c14:	e399                	bnez	a5,80007c1a <.L172>
        clock_update_core_clock();
80007c16:	d4bfc0ef          	jal	80004960 <clock_update_core_clock>

80007c1a <.L172>:
    return (hpm_core_clock + FREQ_1KHz - 1U) / FREQ_1KHz;
80007c1a:	8881a783          	lw	a5,-1912(gp) # 1200088 <hpm_core_clock>
80007c1e:	3e778713          	addi	a4,a5,999
80007c22:	106257b7          	lui	a5,0x10625
80007c26:	dd378793          	addi	a5,a5,-557 # 10624dd3 <_extram_size+0xe624dd3>
80007c2a:	02f737b3          	mulhu	a5,a4,a5
80007c2e:	8399                	srli	a5,a5,0x6
}
80007c30:	853e                	mv	a0,a5
80007c32:	40b2                	lw	ra,12(sp)
80007c34:	0141                	addi	sp,sp,16
80007c36:	8082                	ret

Disassembly of section .text.l1c_dc_invalidate_all:

80007c38 <l1c_dc_invalidate_all>:
{
80007c38:	1141                	addi	sp,sp,-16
80007c3a:	47dd                	li	a5,23
80007c3c:	00f107a3          	sb	a5,15(sp)

80007c40 <.LBB68>:
    write_csr(CSR_MCCTLCOMMAND, cmd);
80007c40:	00f14783          	lbu	a5,15(sp)
80007c44:	7cc79073          	csrw	0x7cc,a5
}
80007c48:	0001                	nop

80007c4a <.LBE68>:
}
80007c4a:	0001                	nop
80007c4c:	0141                	addi	sp,sp,16
80007c4e:	8082                	ret

Disassembly of section .text.init_uart0_pins:

80007c50 <init_uart0_pins>:
#include "board.h"


void init_uart0_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PA00].FUNC_CTL = IOC_PA00_FUNC_CTL_UART0_TXD;
80007c50:	f40407b7          	lui	a5,0xf4040
80007c54:	4709                	li	a4,2
80007c56:	c398                	sw	a4,0(a5)

    HPM_IOC->PAD[IOC_PAD_PA01].FUNC_CTL = IOC_PA01_FUNC_CTL_UART0_RXD;
80007c58:	f40407b7          	lui	a5,0xf4040
80007c5c:	4709                	li	a4,2
80007c5e:	c798                	sw	a4,8(a5)
}
80007c60:	0001                	nop
80007c62:	8082                	ret

Disassembly of section .text.init_uart1_pins:

80007c64 <init_uart1_pins>:

void init_uart1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PY07].FUNC_CTL = IOC_PY07_FUNC_CTL_UART1_TXD;
80007c64:	f4040737          	lui	a4,0xf4040
80007c68:	6785                	lui	a5,0x1
80007c6a:	97ba                	add	a5,a5,a4
80007c6c:	4709                	li	a4,2
80007c6e:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>
    HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL = PIOC_PY07_FUNC_CTL_SOC_PY_07;
80007c72:	f4118737          	lui	a4,0xf4118
80007c76:	6785                	lui	a5,0x1
80007c78:	97ba                	add	a5,a5,a4
80007c7a:	470d                	li	a4,3
80007c7c:	e2e7ac23          	sw	a4,-456(a5) # e38 <__NOR_CFG_OPTION_segment_size__+0x238>

    HPM_IOC->PAD[IOC_PAD_PY06].FUNC_CTL = IOC_PY06_FUNC_CTL_UART1_RXD;
80007c80:	f4040737          	lui	a4,0xf4040
80007c84:	6785                	lui	a5,0x1
80007c86:	97ba                	add	a5,a5,a4
80007c88:	4709                	li	a4,2
80007c8a:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
    HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL = PIOC_PY06_FUNC_CTL_SOC_PY_06;
80007c8e:	f4118737          	lui	a4,0xf4118
80007c92:	6785                	lui	a5,0x1
80007c94:	97ba                	add	a5,a5,a4
80007c96:	470d                	li	a4,3
80007c98:	e2e7a823          	sw	a4,-464(a5) # e30 <__NOR_CFG_OPTION_segment_size__+0x230>
}
80007c9c:	0001                	nop
80007c9e:	8082                	ret

Disassembly of section .text.init_uart14_pins:

80007ca0 <init_uart14_pins>:

void init_uart14_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PF24].FUNC_CTL = IOC_PF24_FUNC_CTL_UART14_TXD;
80007ca0:	f40407b7          	lui	a5,0xf4040
80007ca4:	4709                	li	a4,2
80007ca6:	5ce7a023          	sw	a4,1472(a5) # f40405c0 <__AHB_SRAM_segment_end__+0x3e385c0>

    HPM_IOC->PAD[IOC_PAD_PF25].FUNC_CTL = IOC_PF25_FUNC_CTL_UART14_RXD;
80007caa:	f40407b7          	lui	a5,0xf4040
80007cae:	4709                	li	a4,2
80007cb0:	5ce7a423          	sw	a4,1480(a5) # f40405c8 <__AHB_SRAM_segment_end__+0x3e385c8>
}
80007cb4:	0001                	nop
80007cb6:	8082                	ret

Disassembly of section .text.init_puart_pins:

80007cb8 <init_puart_pins>:

void init_puart_pins(void)
{
    HPM_PIOC->PAD[IOC_PAD_PY00].FUNC_CTL = PIOC_PY00_FUNC_CTL_PURT_TXD;
80007cb8:	f4118737          	lui	a4,0xf4118
80007cbc:	6785                	lui	a5,0x1
80007cbe:	97ba                	add	a5,a5,a4
80007cc0:	4705                	li	a4,1
80007cc2:	e0e7a023          	sw	a4,-512(a5) # e00 <__NOR_CFG_OPTION_segment_size__+0x200>

    HPM_PIOC->PAD[IOC_PAD_PY01].FUNC_CTL = PIOC_PY01_FUNC_CTL_PURT_RXD;
80007cc6:	f4118737          	lui	a4,0xf4118
80007cca:	6785                	lui	a5,0x1
80007ccc:	97ba                	add	a5,a5,a4
80007cce:	4705                	li	a4,1
80007cd0:	e0e7a423          	sw	a4,-504(a5) # e08 <__NOR_CFG_OPTION_segment_size__+0x208>
}
80007cd4:	0001                	nop
80007cd6:	8082                	ret

Disassembly of section .text.init_pwm1_pins:

80007cd8 <init_pwm1_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_TRGM_P_05;
}

void init_pwm1_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PE08].FUNC_CTL = IOC_PE08_FUNC_CTL_PWM1_P_0;
80007cd8:	f40407b7          	lui	a5,0xf4040
80007cdc:	4741                	li	a4,16
80007cde:	44e7a023          	sw	a4,1088(a5) # f4040440 <__AHB_SRAM_segment_end__+0x3e38440>

    HPM_IOC->PAD[IOC_PAD_PE09].FUNC_CTL = IOC_PE09_FUNC_CTL_PWM1_P_1;
80007ce2:	f40407b7          	lui	a5,0xf4040
80007ce6:	4741                	li	a4,16
80007ce8:	44e7a423          	sw	a4,1096(a5) # f4040448 <__AHB_SRAM_segment_end__+0x3e38448>

    HPM_IOC->PAD[IOC_PAD_PE10].FUNC_CTL = IOC_PE10_FUNC_CTL_PWM1_P_2;
80007cec:	f40407b7          	lui	a5,0xf4040
80007cf0:	4741                	li	a4,16
80007cf2:	44e7a823          	sw	a4,1104(a5) # f4040450 <__AHB_SRAM_segment_end__+0x3e38450>

    HPM_IOC->PAD[IOC_PAD_PE11].FUNC_CTL = IOC_PE11_FUNC_CTL_PWM1_P_3;
80007cf6:	f40407b7          	lui	a5,0xf4040
80007cfa:	4741                	li	a4,16
80007cfc:	44e7ac23          	sw	a4,1112(a5) # f4040458 <__AHB_SRAM_segment_end__+0x3e38458>

    HPM_IOC->PAD[IOC_PAD_PE12].FUNC_CTL = IOC_PE12_FUNC_CTL_PWM1_P_4;
80007d00:	f40407b7          	lui	a5,0xf4040
80007d04:	4741                	li	a4,16
80007d06:	46e7a023          	sw	a4,1120(a5) # f4040460 <__AHB_SRAM_segment_end__+0x3e38460>

    HPM_IOC->PAD[IOC_PAD_PE13].FUNC_CTL = IOC_PE13_FUNC_CTL_PWM1_P_5;
80007d0a:	f40407b7          	lui	a5,0xf4040
80007d0e:	4741                	li	a4,16
80007d10:	46e7a423          	sw	a4,1128(a5) # f4040468 <__AHB_SRAM_segment_end__+0x3e38468>
}
80007d14:	0001                	nop
80007d16:	8082                	ret

Disassembly of section .text.init_qeiv2_qei0_ab_pins:

80007d18 <init_qeiv2_qei0_ab_pins>:
    HPM_IOC->PAD[IOC_PAD_PB05].FUNC_CTL = IOC_PB05_FUNC_CTL_QEI0_Z;
}

void init_qeiv2_qei0_ab_pins(void)
{
    HPM_IOC->PAD[IOC_PAD_PB07].FUNC_CTL = IOC_PB07_FUNC_CTL_QEI0_A;
80007d18:	f40407b7          	lui	a5,0xf4040
80007d1c:	4751                	li	a4,20
80007d1e:	12e7ac23          	sw	a4,312(a5) # f4040138 <__AHB_SRAM_segment_end__+0x3e38138>

    HPM_IOC->PAD[IOC_PAD_PB06].FUNC_CTL = IOC_PB06_FUNC_CTL_QEI0_B;
80007d22:	f40407b7          	lui	a5,0xf4040
80007d26:	4751                	li	a4,20
80007d28:	12e7a823          	sw	a4,304(a5) # f4040130 <__AHB_SRAM_segment_end__+0x3e38130>
}
80007d2c:	0001                	nop
80007d2e:	8082                	ret

Disassembly of section .text.init_adc_bldc_pins:

80007d30 <init_adc_bldc_pins>:
}

void init_adc_bldc_pins(void)
{
    /* ADC_IU: ADC0.14 / ADC1.14 */
    HPM_IOC->PAD[IOC_PAD_PF06].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d30:	f40407b7          	lui	a5,0xf4040
80007d34:	10000713          	li	a4,256
80007d38:	52e7a823          	sw	a4,1328(a5) # f4040530 <__AHB_SRAM_segment_end__+0x3e38530>

    /* ADC_IV: ADC0.10 / ADC1.10 */
    HPM_IOC->PAD[IOC_PAD_PF08].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d3c:	f40407b7          	lui	a5,0xf4040
80007d40:	10000713          	li	a4,256
80007d44:	54e7a023          	sw	a4,1344(a5) # f4040540 <__AHB_SRAM_segment_end__+0x3e38540>

    /* ADC_IW: ADC2.11 / ADC3.11 */
    HPM_IOC->PAD[IOC_PAD_PF19].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d48:	f40407b7          	lui	a5,0xf4040
80007d4c:	10000713          	li	a4,256
80007d50:	58e7ac23          	sw	a4,1432(a5) # f4040598 <__AHB_SRAM_segment_end__+0x3e38598>

    /* ADC_A: ADC0.1 / ADC1.1 */
    HPM_IOC->PAD[IOC_PAD_PF10].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d54:	f40407b7          	lui	a5,0xf4040
80007d58:	10000713          	li	a4,256
80007d5c:	54e7a823          	sw	a4,1360(a5) # f4040550 <__AHB_SRAM_segment_end__+0x3e38550>

    /* ADC_B: ADC0.15 / ADC1.15 */
    HPM_IOC->PAD[IOC_PAD_PF07].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d60:	f40407b7          	lui	a5,0xf4040
80007d64:	10000713          	li	a4,256
80007d68:	52e7ac23          	sw	a4,1336(a5) # f4040538 <__AHB_SRAM_segment_end__+0x3e38538>

    /* ADC_C: ADC2.00 / ADC3.00 */
    HPM_IOC->PAD[IOC_PAD_PF27].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d6c:	f40407b7          	lui	a5,0xf4040
80007d70:	10000713          	li	a4,256
80007d74:	5ce7ac23          	sw	a4,1496(a5) # f40405d8 <__AHB_SRAM_segment_end__+0x3e385d8>

    /* ADC_D: ADC2.03 / ADC3.03 */
    HPM_IOC->PAD[IOC_PAD_PF20].FUNC_CTL = IOC_PAD_FUNC_CTL_ANALOG_MASK;
80007d78:	f40407b7          	lui	a5,0xf4040
80007d7c:	10000713          	li	a4,256
80007d80:	5ae7a023          	sw	a4,1440(a5) # f40405a0 <__AHB_SRAM_segment_end__+0x3e385a0>
}
80007d84:	0001                	nop
80007d86:	8082                	ret

Disassembly of section .text.gptmr_check_status:

80007d88 <gptmr_check_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline bool gptmr_check_status(GPTMR_Type *ptr, uint32_t mask)
{
80007d88:	1141                	addi	sp,sp,-16
80007d8a:	c62a                	sw	a0,12(sp)
80007d8c:	c42e                	sw	a1,8(sp)
    return (ptr->SR & mask) == mask;
80007d8e:	47b2                	lw	a5,12(sp)
80007d90:	2007a703          	lw	a4,512(a5)
80007d94:	47a2                	lw	a5,8(sp)
80007d96:	8ff9                	and	a5,a5,a4
80007d98:	4722                	lw	a4,8(sp)
80007d9a:	40f707b3          	sub	a5,a4,a5
80007d9e:	0017b793          	seqz	a5,a5
80007da2:	0ff7f793          	zext.b	a5,a5
}
80007da6:	853e                	mv	a0,a5
80007da8:	0141                	addi	sp,sp,16
80007daa:	8082                	ret

Disassembly of section .text.gptmr_clear_status:

80007dac <gptmr_clear_status>:
 *
 * @param [in] ptr GPTMR base address
 * @param [in] mask channel flag mask
 */
static inline void gptmr_clear_status(GPTMR_Type *ptr, uint32_t mask)
{
80007dac:	1141                	addi	sp,sp,-16
80007dae:	c62a                	sw	a0,12(sp)
80007db0:	c42e                	sw	a1,8(sp)
    ptr->SR = mask;
80007db2:	47b2                	lw	a5,12(sp)
80007db4:	4722                	lw	a4,8(sp)
80007db6:	20e7a023          	sw	a4,512(a5)
}
80007dba:	0001                	nop
80007dbc:	0141                	addi	sp,sp,16
80007dbe:	8082                	ret

Disassembly of section .text.board_init_console:

80007dc0 <board_init_console>:
{
80007dc0:	1101                	addi	sp,sp,-32
80007dc2:	ce06                	sw	ra,28(sp)
    init_uart_pins((UART_Type *) BOARD_CONSOLE_UART_BASE);
80007dc4:	f0040537          	lui	a0,0xf0040
80007dc8:	29a1                	jal	80008220 <init_uart_pins>
    clock_add_to_group(BOARD_CONSOLE_UART_CLK_NAME, 0);
80007dca:	4581                	li	a1,0
80007dcc:	012107b7          	lui	a5,0x1210
80007dd0:	02178513          	addi	a0,a5,33 # 1210021 <__global_pointer$+0xf821>
80007dd4:	ac1fc0ef          	jal	80004894 <clock_add_to_group>
    cfg.type = BOARD_CONSOLE_TYPE;
80007dd8:	c002                	sw	zero,0(sp)
    cfg.base = (uint32_t) BOARD_CONSOLE_UART_BASE;
80007dda:	f00407b7          	lui	a5,0xf0040
80007dde:	c23e                	sw	a5,4(sp)
    cfg.src_freq_in_hz = clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME);
80007de0:	012107b7          	lui	a5,0x1210
80007de4:	02178513          	addi	a0,a5,33 # 1210021 <__global_pointer$+0xf821>
80007de8:	3699                	jal	8000792e <clock_get_frequency>
80007dea:	87aa                	mv	a5,a0
80007dec:	c43e                	sw	a5,8(sp)
    cfg.baudrate = BOARD_CONSOLE_UART_BAUDRATE;
80007dee:	67f1                	lui	a5,0x1c
80007df0:	20078793          	addi	a5,a5,512 # 1c200 <__FLASH_segment_used_size__+0x141b8>
80007df4:	c63e                	sw	a5,12(sp)
    if (status_success != console_init(&cfg)) {
80007df6:	878a                	mv	a5,sp
80007df8:	853e                	mv	a0,a5
80007dfa:	788010ef          	jal	80009582 <console_init>
80007dfe:	87aa                	mv	a5,a0
80007e00:	c391                	beqz	a5,80007e04 <.L48>

80007e02 <.L47>:
        while (1) {
80007e02:	a001                	j	80007e02 <.L47>

80007e04 <.L48>:
}
80007e04:	0001                	nop
80007e06:	40f2                	lw	ra,28(sp)
80007e08:	6105                	addi	sp,sp,32
80007e0a:	8082                	ret

Disassembly of section .text.board_print_clock_freq:

80007e0c <board_print_clock_freq>:
{
80007e0c:	1141                	addi	sp,sp,-16
80007e0e:	c606                	sw	ra,12(sp)
    printf("==============================\n");
80007e10:	800037b7          	lui	a5,0x80003
80007e14:	5bc78513          	addi	a0,a5,1468 # 800035bc <.LC0>
80007e18:	bacfe0ef          	jal	800061c4 <printf>
    printf(" %s clock summary\n", BOARD_NAME);
80007e1c:	800037b7          	lui	a5,0x80003
80007e20:	5dc78593          	addi	a1,a5,1500 # 800035dc <.LC1>
80007e24:	800037b7          	lui	a5,0x80003
80007e28:	5e878513          	addi	a0,a5,1512 # 800035e8 <.LC2>
80007e2c:	b98fe0ef          	jal	800061c4 <printf>
    printf("==============================\n");
80007e30:	800037b7          	lui	a5,0x80003
80007e34:	5bc78513          	addi	a0,a5,1468 # 800035bc <.LC0>
80007e38:	b8cfe0ef          	jal	800061c4 <printf>
    printf("cpu0:\t\t %dHz\n", clock_get_frequency(clock_cpu0));
80007e3c:	4501                	li	a0,0
80007e3e:	3cc5                	jal	8000792e <clock_get_frequency>
80007e40:	87aa                	mv	a5,a0
80007e42:	85be                	mv	a1,a5
80007e44:	800037b7          	lui	a5,0x80003
80007e48:	5fc78513          	addi	a0,a5,1532 # 800035fc <.LC3>
80007e4c:	b78fe0ef          	jal	800061c4 <printf>
    printf("cpu1:\t\t %dHz\n", clock_get_frequency(clock_cpu1));
80007e50:	000807b7          	lui	a5,0x80
80007e54:	00278513          	addi	a0,a5,2 # 80002 <__AXI_SRAM_segment_size__+0x2>
80007e58:	3cd9                	jal	8000792e <clock_get_frequency>
80007e5a:	87aa                	mv	a5,a0
80007e5c:	85be                	mv	a1,a5
80007e5e:	800037b7          	lui	a5,0x80003
80007e62:	60c78513          	addi	a0,a5,1548 # 8000360c <.LC4>
80007e66:	b5efe0ef          	jal	800061c4 <printf>
    printf("ahb:\t\t %luHz\n", clock_get_frequency(clock_ahb0));
80007e6a:	010007b7          	lui	a5,0x1000
80007e6e:	00478513          	addi	a0,a5,4 # 1000004 <_flash_size+0x4>
80007e72:	3c75                	jal	8000792e <clock_get_frequency>
80007e74:	87aa                	mv	a5,a0
80007e76:	85be                	mv	a1,a5
80007e78:	800037b7          	lui	a5,0x80003
80007e7c:	61c78513          	addi	a0,a5,1564 # 8000361c <.LC5>
80007e80:	b44fe0ef          	jal	800061c4 <printf>
    printf("axif:\t\t %dHz\n", clock_get_frequency(clock_axif));
80007e84:	77c1                	lui	a5,0xffff0
80007e86:	00578513          	addi	a0,a5,5 # ffff0005 <__AHB_SRAM_segment_end__+0xfde8005>
80007e8a:	3455                	jal	8000792e <clock_get_frequency>
80007e8c:	87aa                	mv	a5,a0
80007e8e:	85be                	mv	a1,a5
80007e90:	800037b7          	lui	a5,0x80003
80007e94:	62c78513          	addi	a0,a5,1580 # 8000362c <.LC6>
80007e98:	b2cfe0ef          	jal	800061c4 <printf>
    printf("axis:\t\t %dHz\n", clock_get_frequency(clock_axis));
80007e9c:	010107b7          	lui	a5,0x1010
80007ea0:	00678513          	addi	a0,a5,6 # 1010006 <_flash_size+0x10006>
80007ea4:	3469                	jal	8000792e <clock_get_frequency>
80007ea6:	87aa                	mv	a5,a0
80007ea8:	85be                	mv	a1,a5
80007eaa:	800037b7          	lui	a5,0x80003
80007eae:	63c78513          	addi	a0,a5,1596 # 8000363c <.LC7>
80007eb2:	b12fe0ef          	jal	800061c4 <printf>
    printf("axic:\t\t %dHz\n", clock_get_frequency(clock_axic));
80007eb6:	010207b7          	lui	a5,0x1020
80007eba:	00778513          	addi	a0,a5,7 # 1020007 <_flash_size+0x20007>
80007ebe:	3c85                	jal	8000792e <clock_get_frequency>
80007ec0:	87aa                	mv	a5,a0
80007ec2:	85be                	mv	a1,a5
80007ec4:	800037b7          	lui	a5,0x80003
80007ec8:	64c78513          	addi	a0,a5,1612 # 8000364c <.LC8>
80007ecc:	af8fe0ef          	jal	800061c4 <printf>
    printf("axin:\t\t %dHz\n", clock_get_frequency(clock_axin));
80007ed0:	010307b7          	lui	a5,0x1030
80007ed4:	00878513          	addi	a0,a5,8 # 1030008 <_flash_size+0x30008>
80007ed8:	3c99                	jal	8000792e <clock_get_frequency>
80007eda:	87aa                	mv	a5,a0
80007edc:	85be                	mv	a1,a5
80007ede:	800037b7          	lui	a5,0x80003
80007ee2:	65c78513          	addi	a0,a5,1628 # 8000365c <.LC9>
80007ee6:	adefe0ef          	jal	800061c4 <printf>
    printf("xpi0:\t\t %dHz\n", clock_get_frequency(clock_xpi0));
80007eea:	016f07b7          	lui	a5,0x16f0
80007eee:	03f78513          	addi	a0,a5,63 # 16f003f <__SHARE_RAM_segment_end__+0x3f003f>
80007ef2:	3c35                	jal	8000792e <clock_get_frequency>
80007ef4:	87aa                	mv	a5,a0
80007ef6:	85be                	mv	a1,a5
80007ef8:	800037b7          	lui	a5,0x80003
80007efc:	66c78513          	addi	a0,a5,1644 # 8000366c <.LC10>
80007f00:	ac4fe0ef          	jal	800061c4 <printf>
    printf("femc:\t\t %luHz\n", clock_get_frequency(clock_femc));
80007f04:	017007b7          	lui	a5,0x1700
80007f08:	04078513          	addi	a0,a5,64 # 1700040 <__SHARE_RAM_segment_end__+0x400040>
80007f0c:	340d                	jal	8000792e <clock_get_frequency>
80007f0e:	87aa                	mv	a5,a0
80007f10:	85be                	mv	a1,a5
80007f12:	800037b7          	lui	a5,0x80003
80007f16:	67c78513          	addi	a0,a5,1660 # 8000367c <.LC11>
80007f1a:	aaafe0ef          	jal	800061c4 <printf>
    printf("mchtmr0:\t %dHz\n", clock_get_frequency(clock_mchtmr0));
80007f1e:	010607b7          	lui	a5,0x1060
80007f22:	00178513          	addi	a0,a5,1 # 1060001 <_flash_size+0x60001>
80007f26:	3421                	jal	8000792e <clock_get_frequency>
80007f28:	87aa                	mv	a5,a0
80007f2a:	85be                	mv	a1,a5
80007f2c:	800037b7          	lui	a5,0x80003
80007f30:	68c78513          	addi	a0,a5,1676 # 8000368c <.LC12>
80007f34:	a90fe0ef          	jal	800061c4 <printf>
    printf("mchtmr1:\t %dHz\n", clock_get_frequency(clock_mchtmr1));
80007f38:	010807b7          	lui	a5,0x1080
80007f3c:	00378513          	addi	a0,a5,3 # 1080003 <_flash_size+0x80003>
80007f40:	32fd                	jal	8000792e <clock_get_frequency>
80007f42:	87aa                	mv	a5,a0
80007f44:	85be                	mv	a1,a5
80007f46:	800037b7          	lui	a5,0x80003
80007f4a:	69c78513          	addi	a0,a5,1692 # 8000369c <.LC13>
80007f4e:	a76fe0ef          	jal	800061c4 <printf>
    printf("==============================\n");
80007f52:	800037b7          	lui	a5,0x80003
80007f56:	5bc78513          	addi	a0,a5,1468 # 800035bc <.LC0>
80007f5a:	a6afe0ef          	jal	800061c4 <printf>
}
80007f5e:	0001                	nop
80007f60:	40b2                	lw	ra,12(sp)
80007f62:	0141                	addi	sp,sp,16
80007f64:	8082                	ret

Disassembly of section .text.board_turnoff_rgb_led:

80007f66 <board_turnoff_rgb_led>:
{
80007f66:	1141                	addi	sp,sp,-16
    uint32_t pad_ctl = IOC_PAD_PAD_CTL_PE_SET(1) | IOC_PAD_PAD_CTL_PS_SET(BOARD_LED_OFF_LEVEL);
80007f68:	000207b7          	lui	a5,0x20
80007f6c:	c63e                	sw	a5,12(sp)
    HPM_IOC->PAD[IOC_PAD_PE14].FUNC_CTL = IOC_PE14_FUNC_CTL_GPIO_E_14;
80007f6e:	f40407b7          	lui	a5,0xf4040
80007f72:	4607a823          	sw	zero,1136(a5) # f4040470 <__AHB_SRAM_segment_end__+0x3e38470>
    HPM_IOC->PAD[IOC_PAD_PE15].FUNC_CTL = IOC_PE15_FUNC_CTL_GPIO_E_15;
80007f76:	f40407b7          	lui	a5,0xf4040
80007f7a:	4607ac23          	sw	zero,1144(a5) # f4040478 <__AHB_SRAM_segment_end__+0x3e38478>
    HPM_IOC->PAD[IOC_PAD_PE04].FUNC_CTL = IOC_PE04_FUNC_CTL_GPIO_E_04;
80007f7e:	f40407b7          	lui	a5,0xf4040
80007f82:	4207a023          	sw	zero,1056(a5) # f4040420 <__AHB_SRAM_segment_end__+0x3e38420>
    HPM_IOC->PAD[IOC_PAD_PE14].PAD_CTL = pad_ctl;
80007f86:	f40407b7          	lui	a5,0xf4040
80007f8a:	4732                	lw	a4,12(sp)
80007f8c:	46e7aa23          	sw	a4,1140(a5) # f4040474 <__AHB_SRAM_segment_end__+0x3e38474>
    HPM_IOC->PAD[IOC_PAD_PE15].PAD_CTL = pad_ctl;
80007f90:	f40407b7          	lui	a5,0xf4040
80007f94:	4732                	lw	a4,12(sp)
80007f96:	46e7ae23          	sw	a4,1148(a5) # f404047c <__AHB_SRAM_segment_end__+0x3e3847c>
    HPM_IOC->PAD[IOC_PAD_PE04].PAD_CTL = pad_ctl;
80007f9a:	f40407b7          	lui	a5,0xf4040
80007f9e:	4732                	lw	a4,12(sp)
80007fa0:	42e7a223          	sw	a4,1060(a5) # f4040424 <__AHB_SRAM_segment_end__+0x3e38424>
}
80007fa4:	0001                	nop
80007fa6:	0141                	addi	sp,sp,16
80007fa8:	8082                	ret

Disassembly of section .text.board_init:

80007faa <board_init>:
{
80007faa:	1141                	addi	sp,sp,-16
80007fac:	c606                	sw	ra,12(sp)
    board_turnoff_rgb_led();
80007fae:	3f65                	jal	80007f66 <board_turnoff_rgb_led>
    board_init_clock();
80007fb0:	b8bfc0ef          	jal	80004b3a <board_init_clock>
    board_init_console();
80007fb4:	3531                	jal	80007dc0 <board_init_console>
    board_init_pmp();
80007fb6:	2015                	jal	80007fda <board_init_pmp>
    board_print_clock_freq();
80007fb8:	3d91                	jal	80007e0c <board_print_clock_freq>
    board_print_banner();
80007fba:	b43fc0ef          	jal	80004afc <board_print_banner>
}
80007fbe:	0001                	nop
80007fc0:	40b2                	lw	ra,12(sp)
80007fc2:	0141                	addi	sp,sp,16
80007fc4:	8082                	ret

Disassembly of section .text.board_delay_ms:

80007fc6 <board_delay_ms>:
{
80007fc6:	1101                	addi	sp,sp,-32
80007fc8:	ce06                	sw	ra,28(sp)
80007fca:	c62a                	sw	a0,12(sp)
    clock_cpu_delay_ms(ms);
80007fcc:	4532                	lw	a0,12(sp)
80007fce:	901fc0ef          	jal	800048ce <clock_cpu_delay_ms>
}
80007fd2:	0001                	nop
80007fd4:	40f2                	lw	ra,28(sp)
80007fd6:	6105                	addi	sp,sp,32
80007fd8:	8082                	ret

Disassembly of section .text.board_init_pmp:

80007fda <board_init_pmp>:
{
80007fda:	712d                	addi	sp,sp,-288
80007fdc:	10112e23          	sw	ra,284(sp)
    pmp_entry_t pmp_entry[16] = {0};
80007fe0:	878a                	mv	a5,sp
80007fe2:	10000713          	li	a4,256
80007fe6:	863a                	mv	a2,a4
80007fe8:	4581                	li	a1,0
80007fea:	853e                	mv	a0,a5
80007fec:	2c2020ef          	jal	8000a2ae <memset>
    uint8_t index = 0;
80007ff0:	100107a3          	sb	zero,271(sp)
    pmp_entry[index].pmp_addr = 0xFFFFFFFF;
80007ff4:	10f14783          	lbu	a5,271(sp)
80007ff8:	0792                	slli	a5,a5,0x4
80007ffa:	11078793          	addi	a5,a5,272
80007ffe:	978a                	add	a5,a5,sp
80008000:	577d                	li	a4,-1
80008002:	eee7aa23          	sw	a4,-268(a5)
    pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
80008006:	10f14783          	lbu	a5,271(sp)
8000800a:	0792                	slli	a5,a5,0x4
8000800c:	11078793          	addi	a5,a5,272
80008010:	978a                	add	a5,a5,sp
80008012:	477d                	li	a4,31
80008014:	eee78823          	sb	a4,-272(a5)
    index++;
80008018:	10f14783          	lbu	a5,271(sp)
8000801c:	0785                	addi	a5,a5,1
8000801e:	10f107a3          	sb	a5,271(sp)
    start_addr = (uint32_t) __noncacheable_start__;
80008022:	012807b7          	lui	a5,0x1280
80008026:	00078793          	mv	a5,a5
8000802a:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t) __noncacheable_end__;
8000802e:	012c07b7          	lui	a5,0x12c0
80008032:	00078793          	mv	a5,a5
80008036:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
8000803a:	10412703          	lw	a4,260(sp)
8000803e:	10812783          	lw	a5,264(sp)
80008042:	40f707b3          	sub	a5,a4,a5
80008046:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
8000804a:	10012783          	lw	a5,256(sp)
8000804e:	c7e1                	beqz	a5,80008116 <.L127>
        assert((length & (length - 1U)) == 0U);
80008050:	10012783          	lw	a5,256(sp)
80008054:	fff78713          	addi	a4,a5,-1 # 12bffff <__AXI_SRAM_segment_end__+0x3ffff>
80008058:	10012783          	lw	a5,256(sp)
8000805c:	8ff9                	and	a5,a5,a4
8000805e:	cf89                	beqz	a5,80008078 <.L128>
80008060:	20500613          	li	a2,517
80008064:	800047b7          	lui	a5,0x80004
80008068:	9bc78593          	addi	a1,a5,-1604 # 800039bc <.LC21>
8000806c:	800047b7          	lui	a5,0x80004
80008070:	9f878513          	addi	a0,a5,-1544 # 800039f8 <.LC22>
80008074:	aabfd0ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

80008078 <.L128>:
        assert((start_addr & (length - 1U)) == 0U);
80008078:	10012783          	lw	a5,256(sp)
8000807c:	fff78713          	addi	a4,a5,-1
80008080:	10812783          	lw	a5,264(sp)
80008084:	8ff9                	and	a5,a5,a4
80008086:	cf89                	beqz	a5,800080a0 <.L129>
80008088:	20600613          	li	a2,518
8000808c:	800047b7          	lui	a5,0x80004
80008090:	9bc78593          	addi	a1,a5,-1604 # 800039bc <.LC21>
80008094:	800047b7          	lui	a5,0x80004
80008098:	a1878513          	addi	a0,a5,-1512 # 80003a18 <.LC23>
8000809c:	a83fd0ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

800080a0 <.L129>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
800080a0:	10012783          	lw	a5,256(sp)
800080a4:	0017d713          	srli	a4,a5,0x1
800080a8:	10812783          	lw	a5,264(sp)
800080ac:	97ba                	add	a5,a5,a4
800080ae:	fff78713          	addi	a4,a5,-1
800080b2:	10f14783          	lbu	a5,271(sp)
800080b6:	8309                	srli	a4,a4,0x2
800080b8:	0792                	slli	a5,a5,0x4
800080ba:	11078793          	addi	a5,a5,272
800080be:	978a                	add	a5,a5,sp
800080c0:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
800080c4:	10f14783          	lbu	a5,271(sp)
800080c8:	0792                	slli	a5,a5,0x4
800080ca:	11078793          	addi	a5,a5,272
800080ce:	978a                	add	a5,a5,sp
800080d0:	477d                	li	a4,31
800080d2:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
800080d6:	10012783          	lw	a5,256(sp)
800080da:	0017d713          	srli	a4,a5,0x1
800080de:	10812783          	lw	a5,264(sp)
800080e2:	97ba                	add	a5,a5,a4
800080e4:	fff78713          	addi	a4,a5,-1
800080e8:	10f14783          	lbu	a5,271(sp)
800080ec:	8309                	srli	a4,a4,0x2
800080ee:	0792                	slli	a5,a5,0x4
800080f0:	11078793          	addi	a5,a5,272
800080f4:	978a                	add	a5,a5,sp
800080f6:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
800080fa:	10f14783          	lbu	a5,271(sp)
800080fe:	0792                	slli	a5,a5,0x4
80008100:	11078793          	addi	a5,a5,272
80008104:	978a                	add	a5,a5,sp
80008106:	473d                	li	a4,15
80008108:	eee78c23          	sb	a4,-264(a5)
        index++;
8000810c:	10f14783          	lbu	a5,271(sp)
80008110:	0785                	addi	a5,a5,1
80008112:	10f107a3          	sb	a5,271(sp)

80008116 <.L127>:
    start_addr = (uint32_t)__share_mem_start__;
80008116:	012fc7b7          	lui	a5,0x12fc
8000811a:	00078793          	mv	a5,a5
8000811e:	10f12423          	sw	a5,264(sp)
    end_addr = (uint32_t)__share_mem_end__;
80008122:	013007b7          	lui	a5,0x1300
80008126:	00078793          	mv	a5,a5
8000812a:	10f12223          	sw	a5,260(sp)
    length = end_addr - start_addr;
8000812e:	10412703          	lw	a4,260(sp)
80008132:	10812783          	lw	a5,264(sp)
80008136:	40f707b3          	sub	a5,a4,a5
8000813a:	10f12023          	sw	a5,256(sp)
    if (length > 0) {
8000813e:	10012783          	lw	a5,256(sp)
80008142:	c7e1                	beqz	a5,8000820a <.L130>
        assert((length & (length - 1U)) == 0U);
80008144:	10012783          	lw	a5,256(sp)
80008148:	fff78713          	addi	a4,a5,-1 # 12fffff <__SHARE_RAM_segment_start__+0x3fff>
8000814c:	10012783          	lw	a5,256(sp)
80008150:	8ff9                	and	a5,a5,a4
80008152:	cf89                	beqz	a5,8000816c <.L131>
80008154:	21600613          	li	a2,534
80008158:	800047b7          	lui	a5,0x80004
8000815c:	9bc78593          	addi	a1,a5,-1604 # 800039bc <.LC21>
80008160:	800047b7          	lui	a5,0x80004
80008164:	9f878513          	addi	a0,a5,-1544 # 800039f8 <.LC22>
80008168:	9b7fd0ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

8000816c <.L131>:
        assert((start_addr & (length - 1U)) == 0U);
8000816c:	10012783          	lw	a5,256(sp)
80008170:	fff78713          	addi	a4,a5,-1
80008174:	10812783          	lw	a5,264(sp)
80008178:	8ff9                	and	a5,a5,a4
8000817a:	cf89                	beqz	a5,80008194 <.L132>
8000817c:	21700613          	li	a2,535
80008180:	800047b7          	lui	a5,0x80004
80008184:	9bc78593          	addi	a1,a5,-1604 # 800039bc <.LC21>
80008188:	800047b7          	lui	a5,0x80004
8000818c:	a1878513          	addi	a0,a5,-1512 # 80003a18 <.LC23>
80008190:	98ffd0ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

80008194 <.L132>:
        pmp_entry[index].pmp_addr = PMP_NAPOT_ADDR(start_addr, length);
80008194:	10012783          	lw	a5,256(sp)
80008198:	0017d713          	srli	a4,a5,0x1
8000819c:	10812783          	lw	a5,264(sp)
800081a0:	97ba                	add	a5,a5,a4
800081a2:	fff78713          	addi	a4,a5,-1
800081a6:	10f14783          	lbu	a5,271(sp)
800081aa:	8309                	srli	a4,a4,0x2
800081ac:	0792                	slli	a5,a5,0x4
800081ae:	11078793          	addi	a5,a5,272
800081b2:	978a                	add	a5,a5,sp
800081b4:	eee7aa23          	sw	a4,-268(a5)
        pmp_entry[index].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
800081b8:	10f14783          	lbu	a5,271(sp)
800081bc:	0792                	slli	a5,a5,0x4
800081be:	11078793          	addi	a5,a5,272
800081c2:	978a                	add	a5,a5,sp
800081c4:	477d                	li	a4,31
800081c6:	eee78823          	sb	a4,-272(a5)
        pmp_entry[index].pma_addr = PMA_NAPOT_ADDR(start_addr, length);
800081ca:	10012783          	lw	a5,256(sp)
800081ce:	0017d713          	srli	a4,a5,0x1
800081d2:	10812783          	lw	a5,264(sp)
800081d6:	97ba                	add	a5,a5,a4
800081d8:	fff78713          	addi	a4,a5,-1
800081dc:	10f14783          	lbu	a5,271(sp)
800081e0:	8309                	srli	a4,a4,0x2
800081e2:	0792                	slli	a5,a5,0x4
800081e4:	11078793          	addi	a5,a5,272
800081e8:	978a                	add	a5,a5,sp
800081ea:	eee7ae23          	sw	a4,-260(a5)
        pmp_entry[index].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
800081ee:	10f14783          	lbu	a5,271(sp)
800081f2:	0792                	slli	a5,a5,0x4
800081f4:	11078793          	addi	a5,a5,272
800081f8:	978a                	add	a5,a5,sp
800081fa:	473d                	li	a4,15
800081fc:	eee78c23          	sb	a4,-264(a5)
        index++;
80008200:	10f14783          	lbu	a5,271(sp)
80008204:	0785                	addi	a5,a5,1
80008206:	10f107a3          	sb	a5,271(sp)

8000820a <.L130>:
    pmp_config(&pmp_entry[0], index);
8000820a:	10f14703          	lbu	a4,271(sp)
8000820e:	878a                	mv	a5,sp
80008210:	85ba                	mv	a1,a4
80008212:	853e                	mv	a0,a5
80008214:	2b89                	jal	80008766 <pmp_config>
}
80008216:	0001                	nop
80008218:	11c12083          	lw	ra,284(sp)
8000821c:	6115                	addi	sp,sp,288
8000821e:	8082                	ret

Disassembly of section .text.init_uart_pins:

80008220 <init_uart_pins>:
    }
}
#endif

void init_uart_pins(UART_Type *ptr)
{
80008220:	1101                	addi	sp,sp,-32
80008222:	ce06                	sw	ra,28(sp)
80008224:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_UART0) {
80008226:	4732                	lw	a4,12(sp)
80008228:	f00407b7          	lui	a5,0xf0040
8000822c:	00f71463          	bne	a4,a5,80008234 <.L252>
        init_uart0_pins();
80008230:	3405                	jal	80007c50 <init_uart0_pins>
    } else if (ptr == HPM_PUART) {
        init_puart_pins();
    } else {
        ;
    }
}
80008232:	a02d                	j	8000825c <.L256>

80008234 <.L252>:
    } else if (ptr == HPM_UART1) {
80008234:	4732                	lw	a4,12(sp)
80008236:	f00447b7          	lui	a5,0xf0044
8000823a:	00f71463          	bne	a4,a5,80008242 <.L254>
        init_uart1_pins();
8000823e:	341d                	jal	80007c64 <init_uart1_pins>
}
80008240:	a831                	j	8000825c <.L256>

80008242 <.L254>:
    } else if (ptr == HPM_UART14) {
80008242:	4732                	lw	a4,12(sp)
80008244:	f01987b7          	lui	a5,0xf0198
80008248:	00f71463          	bne	a4,a5,80008250 <.L255>
        init_uart14_pins();
8000824c:	3c91                	jal	80007ca0 <init_uart14_pins>
}
8000824e:	a039                	j	8000825c <.L256>

80008250 <.L255>:
    } else if (ptr == HPM_PUART) {
80008250:	4732                	lw	a4,12(sp)
80008252:	f41247b7          	lui	a5,0xf4124
80008256:	00f71363          	bne	a4,a5,8000825c <.L256>
        init_puart_pins();
8000825a:	3cb9                	jal	80007cb8 <init_puart_pins>

8000825c <.L256>:
}
8000825c:	0001                	nop
8000825e:	40f2                	lw	ra,28(sp)
80008260:	6105                	addi	sp,sp,32
80008262:	8082                	ret

Disassembly of section .text.init_qei_trgm_pins:

80008264 <init_qei_trgm_pins>:
{
    init_qeiv2_uvw_pins(BOARD_BLDC_QEIV2_BASE);
}

void init_qei_trgm_pins(void)
{
80008264:	1141                	addi	sp,sp,-16
80008266:	c606                	sw	ra,12(sp)
    init_qeiv2_ab_pins(BOARD_BLDC_QEIV2_BASE);
80008268:	f0400537          	lui	a0,0xf0400
8000826c:	2015                	jal	80008290 <init_qeiv2_ab_pins>
}
8000826e:	0001                	nop
80008270:	40b2                	lw	ra,12(sp)
80008272:	0141                	addi	sp,sp,16
80008274:	8082                	ret

Disassembly of section .text.init_pwm_pins:

80008276 <init_pwm_pins>:

void init_pwm_pins(PWMV2_Type *ptr)
{
80008276:	1101                	addi	sp,sp,-32
80008278:	ce06                	sw	ra,28(sp)
8000827a:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_PWM1) {
8000827c:	4732                	lw	a4,12(sp)
8000827e:	f04247b7          	lui	a5,0xf0424
80008282:	00f71363          	bne	a4,a5,80008288 <.L278>
        init_pwm1_pins();
80008286:	3c89                	jal	80007cd8 <init_pwm1_pins>

80008288 <.L278>:
    } else {
        ;
    }
}
80008288:	0001                	nop
8000828a:	40f2                	lw	ra,28(sp)
8000828c:	6105                	addi	sp,sp,32
8000828e:	8082                	ret

Disassembly of section .text.init_qeiv2_ab_pins:

80008290 <init_qeiv2_ab_pins>:
        init_qeiv2_qei0_uvw_pins();
    }
}

void init_qeiv2_ab_pins(QEIV2_Type *ptr)
{
80008290:	1101                	addi	sp,sp,-32
80008292:	ce06                	sw	ra,28(sp)
80008294:	c62a                	sw	a0,12(sp)
    if (ptr == HPM_QEI0) {
80008296:	4732                	lw	a4,12(sp)
80008298:	f04007b7          	lui	a5,0xf0400
8000829c:	00f71363          	bne	a4,a5,800082a2 <.L296>
        init_qeiv2_qei0_ab_pins();
800082a0:	3ca5                	jal	80007d18 <init_qeiv2_qei0_ab_pins>

800082a2 <.L296>:
    }
}
800082a2:	0001                	nop
800082a4:	40f2                	lw	ra,28(sp)
800082a6:	6105                	addi	sp,sp,32
800082a8:	8082                	ret

Disassembly of section .text.uart_modem_config:

800082aa <uart_modem_config>:
 *
 * @param [in] ptr UART base address
 * @param config Pointer to modem config struct
 */
static inline void uart_modem_config(UART_Type *ptr, uart_modem_config_t *config)
{
800082aa:	1141                	addi	sp,sp,-16
800082ac:	c62a                	sw	a0,12(sp)
800082ae:	c42e                	sw	a1,8(sp)
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
800082b0:	47a2                	lw	a5,8(sp)
800082b2:	0007c783          	lbu	a5,0(a5) # f0400000 <__AHB_SRAM_segment_end__+0x1f8000>
800082b6:	0796                	slli	a5,a5,0x5
800082b8:	0207f713          	andi	a4,a5,32
        | UART_MCR_LOOP_SET(config->loop_back_en)
800082bc:	47a2                	lw	a5,8(sp)
800082be:	0017c783          	lbu	a5,1(a5)
800082c2:	0792                	slli	a5,a5,0x4
800082c4:	8bc1                	andi	a5,a5,16
800082c6:	8f5d                	or	a4,a4,a5
        | UART_MCR_RTS_SET(!config->set_rts_high);
800082c8:	47a2                	lw	a5,8(sp)
800082ca:	0027c783          	lbu	a5,2(a5)
800082ce:	0017c793          	xori	a5,a5,1
800082d2:	0ff7f793          	zext.b	a5,a5
800082d6:	0786                	slli	a5,a5,0x1
800082d8:	8b89                	andi	a5,a5,2
800082da:	8f5d                	or	a4,a4,a5
    ptr->MCR = UART_MCR_AFE_SET(config->auto_flow_ctrl_en)
800082dc:	47b2                	lw	a5,12(sp)
800082de:	db98                	sw	a4,48(a5)
}
800082e0:	0001                	nop
800082e2:	0141                	addi	sp,sp,16
800082e4:	8082                	ret

Disassembly of section .text.uart_disable_irq:

800082e6 <uart_disable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be disabled
 */
static inline void uart_disable_irq(UART_Type *ptr, uint32_t irq_mask)
{
800082e6:	1141                	addi	sp,sp,-16
800082e8:	c62a                	sw	a0,12(sp)
800082ea:	c42e                	sw	a1,8(sp)
    ptr->IER &= ~irq_mask;
800082ec:	47b2                	lw	a5,12(sp)
800082ee:	53d8                	lw	a4,36(a5)
800082f0:	47a2                	lw	a5,8(sp)
800082f2:	fff7c793          	not	a5,a5
800082f6:	8f7d                	and	a4,a4,a5
800082f8:	47b2                	lw	a5,12(sp)
800082fa:	d3d8                	sw	a4,36(a5)
}
800082fc:	0001                	nop
800082fe:	0141                	addi	sp,sp,16
80008300:	8082                	ret

Disassembly of section .text.uart_enable_irq:

80008302 <uart_enable_irq>:
 *
 * @param [in] ptr UART base address
 * @param irq_mask IRQ mask value to be enabled
 */
static inline void uart_enable_irq(UART_Type *ptr, uint32_t irq_mask)
{
80008302:	1141                	addi	sp,sp,-16
80008304:	c62a                	sw	a0,12(sp)
80008306:	c42e                	sw	a1,8(sp)
    ptr->IER |= irq_mask;
80008308:	47b2                	lw	a5,12(sp)
8000830a:	53d8                	lw	a4,36(a5)
8000830c:	47a2                	lw	a5,8(sp)
8000830e:	8f5d                	or	a4,a4,a5
80008310:	47b2                	lw	a5,12(sp)
80008312:	d3d8                	sw	a4,36(a5)
}
80008314:	0001                	nop
80008316:	0141                	addi	sp,sp,16
80008318:	8082                	ret

Disassembly of section .text.uart_default_config:

8000831a <uart_default_config>:
{
8000831a:	1141                	addi	sp,sp,-16
8000831c:	c62a                	sw	a0,12(sp)
8000831e:	c42e                	sw	a1,8(sp)
    config->baudrate = 115200;
80008320:	47a2                	lw	a5,8(sp)
80008322:	6771                	lui	a4,0x1c
80008324:	20070713          	addi	a4,a4,512 # 1c200 <__FLASH_segment_used_size__+0x141b8>
80008328:	c3d8                	sw	a4,4(a5)
    config->word_length = word_length_8_bits;
8000832a:	47a2                	lw	a5,8(sp)
8000832c:	470d                	li	a4,3
8000832e:	00e784a3          	sb	a4,9(a5)
    config->parity = parity_none;
80008332:	47a2                	lw	a5,8(sp)
80008334:	00078523          	sb	zero,10(a5)
    config->num_of_stop_bits = stop_bits_1;
80008338:	47a2                	lw	a5,8(sp)
8000833a:	00078423          	sb	zero,8(a5)
    config->fifo_enable = true;
8000833e:	47a2                	lw	a5,8(sp)
80008340:	4705                	li	a4,1
80008342:	00e78723          	sb	a4,14(a5)
    config->rx_fifo_level = uart_rx_fifo_trg_not_empty;
80008346:	47a2                	lw	a5,8(sp)
80008348:	00078623          	sb	zero,12(a5)
    config->tx_fifo_level = uart_tx_fifo_trg_not_full;
8000834c:	47a2                	lw	a5,8(sp)
8000834e:	477d                	li	a4,31
80008350:	00e785a3          	sb	a4,11(a5)
    config->dma_enable = false;
80008354:	47a2                	lw	a5,8(sp)
80008356:	000786a3          	sb	zero,13(a5)
    config->modem_config.auto_flow_ctrl_en = false;
8000835a:	47a2                	lw	a5,8(sp)
8000835c:	000787a3          	sb	zero,15(a5)
    config->modem_config.loop_back_en = false;
80008360:	47a2                	lw	a5,8(sp)
80008362:	00078823          	sb	zero,16(a5)
    config->modem_config.set_rts_high = false;
80008366:	47a2                	lw	a5,8(sp)
80008368:	000788a3          	sb	zero,17(a5)
    config->rxidle_config.detect_enable = false;
8000836c:	47a2                	lw	a5,8(sp)
8000836e:	00078923          	sb	zero,18(a5)
    config->rxidle_config.detect_irq_enable = false;
80008372:	47a2                	lw	a5,8(sp)
80008374:	000789a3          	sb	zero,19(a5)
    config->rxidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80008378:	47a2                	lw	a5,8(sp)
8000837a:	00078a23          	sb	zero,20(a5)
    config->rxidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
8000837e:	47a2                	lw	a5,8(sp)
80008380:	4729                	li	a4,10
80008382:	00e78aa3          	sb	a4,21(a5)
    config->txidle_config.detect_enable = false;
80008386:	47a2                	lw	a5,8(sp)
80008388:	00078b23          	sb	zero,22(a5)
    config->txidle_config.detect_irq_enable = false;
8000838c:	47a2                	lw	a5,8(sp)
8000838e:	00078ba3          	sb	zero,23(a5)
    config->txidle_config.idle_cond = uart_rxline_idle_cond_rxline_logic_one;
80008392:	47a2                	lw	a5,8(sp)
80008394:	00078c23          	sb	zero,24(a5)
    config->txidle_config.threshold = 10; /* 10-bit for typical UART configuration (8-N-1) */
80008398:	47a2                	lw	a5,8(sp)
8000839a:	4729                	li	a4,10
8000839c:	00e78ca3          	sb	a4,25(a5)
    config->rx_enable = true;
800083a0:	47a2                	lw	a5,8(sp)
800083a2:	4705                	li	a4,1
800083a4:	00e78d23          	sb	a4,26(a5)
}
800083a8:	0001                	nop
800083aa:	0141                	addi	sp,sp,16
800083ac:	8082                	ret

Disassembly of section .text.uart_calculate_baudrate:

800083ae <uart_calculate_baudrate>:
{
800083ae:	711d                	addi	sp,sp,-96
800083b0:	ce86                	sw	ra,92(sp)
800083b2:	cca2                	sw	s0,88(sp)
800083b4:	caa6                	sw	s1,84(sp)
800083b6:	c8ca                	sw	s2,80(sp)
800083b8:	c6ce                	sw	s3,76(sp)
800083ba:	c4d2                	sw	s4,72(sp)
800083bc:	c2d6                	sw	s5,68(sp)
800083be:	c0da                	sw	s6,64(sp)
800083c0:	de5e                	sw	s7,60(sp)
800083c2:	dc62                	sw	s8,56(sp)
800083c4:	da66                	sw	s9,52(sp)
800083c6:	c62a                	sw	a0,12(sp)
800083c8:	c42e                	sw	a1,8(sp)
800083ca:	c232                	sw	a2,4(sp)
800083cc:	c036                	sw	a3,0(sp)
    if ((div_out == NULL) || (!freq) || (!baudrate)
800083ce:	4692                	lw	a3,4(sp)
800083d0:	ca9d                	beqz	a3,80008406 <.L6>
800083d2:	46b2                	lw	a3,12(sp)
800083d4:	ca8d                	beqz	a3,80008406 <.L6>
800083d6:	46a2                	lw	a3,8(sp)
800083d8:	c69d                	beqz	a3,80008406 <.L6>
            || (baudrate < HPM_UART_MINIMUM_BAUDRATE)
800083da:	4622                	lw	a2,8(sp)
800083dc:	0c700693          	li	a3,199
800083e0:	02c6f363          	bgeu	a3,a2,80008406 <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MIN < baudrate * HPM_UART_OSC_MIN)
800083e4:	46a2                	lw	a3,8(sp)
800083e6:	068e                	slli	a3,a3,0x3
800083e8:	4632                	lw	a2,12(sp)
800083ea:	00d66e63          	bltu	a2,a3,80008406 <.L6>
            || (freq / HPM_UART_BAUDRATE_DIV_MAX > (baudrate * HPM_UART_OSC_MAX))) {
800083ee:	4632                	lw	a2,12(sp)
800083f0:	800086b7          	lui	a3,0x80008
800083f4:	0685                	addi	a3,a3,1 # 80008001 <board_init_pmp+0x27>
800083f6:	02d636b3          	mulhu	a3,a2,a3
800083fa:	00f6d613          	srli	a2,a3,0xf
800083fe:	46a2                	lw	a3,8(sp)
80008400:	0696                	slli	a3,a3,0x5
80008402:	00c6f463          	bgeu	a3,a2,8000840a <.L7>

80008406 <.L6>:
        return 0;
80008406:	4781                	li	a5,0
80008408:	a2fd                	j	800085f6 <.L8>

8000840a <.L7>:
    tmp = ((uint64_t)freq * HPM_UART_BAUDRATE_SCALE) / baudrate;
8000840a:	46b2                	lw	a3,12(sp)
8000840c:	8736                	mv	a4,a3
8000840e:	4781                	li	a5,0
80008410:	3e800693          	li	a3,1000
80008414:	02d78633          	mul	a2,a5,a3
80008418:	4681                	li	a3,0
8000841a:	02d706b3          	mul	a3,a4,a3
8000841e:	9636                	add	a2,a2,a3
80008420:	3e800693          	li	a3,1000
80008424:	02d705b3          	mul	a1,a4,a3
80008428:	02d738b3          	mulhu	a7,a4,a3
8000842c:	882e                	mv	a6,a1
8000842e:	011607b3          	add	a5,a2,a7
80008432:	88be                	mv	a7,a5
80008434:	47a2                	lw	a5,8(sp)
80008436:	833e                	mv	t1,a5
80008438:	4381                	li	t2,0
8000843a:	861a                	mv	a2,t1
8000843c:	869e                	mv	a3,t2
8000843e:	8542                	mv	a0,a6
80008440:	85c6                	mv	a1,a7
80008442:	580010ef          	jal	800099c2 <__udivdi3>
80008446:	872a                	mv	a4,a0
80008448:	87ae                	mv	a5,a1
8000844a:	d03a                	sw	a4,32(sp)
8000844c:	d23e                	sw	a5,36(sp)
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
8000844e:	47a1                	li	a5,8
80008450:	d63e                	sw	a5,44(sp)
80008452:	aa61                	j	800085ea <.L9>

80008454 <.L21>:
        delta = 0;
80008454:	d402                	sw	zero,40(sp)
        div = (uint32_t)((tmp + osc * (HPM_UART_BAUDRATE_SCALE / 2)) / (osc * HPM_UART_BAUDRATE_SCALE));
80008456:	5732                	lw	a4,44(sp)
80008458:	87ba                	mv	a5,a4
8000845a:	078a                	slli	a5,a5,0x2
8000845c:	97ba                	add	a5,a5,a4
8000845e:	00279713          	slli	a4,a5,0x2
80008462:	97ba                	add	a5,a5,a4
80008464:	00279713          	slli	a4,a5,0x2
80008468:	97ba                	add	a5,a5,a4
8000846a:	078a                	slli	a5,a5,0x2
8000846c:	843e                	mv	s0,a5
8000846e:	4481                	li	s1,0
80008470:	5602                	lw	a2,32(sp)
80008472:	5692                	lw	a3,36(sp)
80008474:	00c40733          	add	a4,s0,a2
80008478:	85ba                	mv	a1,a4
8000847a:	0085b5b3          	sltu	a1,a1,s0
8000847e:	00d487b3          	add	a5,s1,a3
80008482:	00f586b3          	add	a3,a1,a5
80008486:	87b6                	mv	a5,a3
80008488:	853a                	mv	a0,a4
8000848a:	85be                	mv	a1,a5
8000848c:	5732                	lw	a4,44(sp)
8000848e:	87ba                	mv	a5,a4
80008490:	078a                	slli	a5,a5,0x2
80008492:	97ba                	add	a5,a5,a4
80008494:	00279713          	slli	a4,a5,0x2
80008498:	97ba                	add	a5,a5,a4
8000849a:	00279713          	slli	a4,a5,0x2
8000849e:	97ba                	add	a5,a5,a4
800084a0:	078e                	slli	a5,a5,0x3
800084a2:	8b3e                	mv	s6,a5
800084a4:	4b81                	li	s7,0
800084a6:	865a                	mv	a2,s6
800084a8:	86de                	mv	a3,s7
800084aa:	518010ef          	jal	800099c2 <__udivdi3>
800084ae:	872a                	mv	a4,a0
800084b0:	87ae                	mv	a5,a1
800084b2:	ce3a                	sw	a4,28(sp)
        if (div < HPM_UART_BAUDRATE_DIV_MIN || div > HPM_UART_BAUDRATE_DIV_MAX) {
800084b4:	47f2                	lw	a5,28(sp)
800084b6:	12078463          	beqz	a5,800085de <.L24>
800084ba:	4772                	lw	a4,28(sp)
800084bc:	67c1                	lui	a5,0x10
800084be:	12f77063          	bgeu	a4,a5,800085de <.L24>
        if ((div * osc * HPM_UART_BAUDRATE_SCALE) > tmp) {
800084c2:	4772                	lw	a4,28(sp)
800084c4:	57b2                	lw	a5,44(sp)
800084c6:	02f70733          	mul	a4,a4,a5
800084ca:	87ba                	mv	a5,a4
800084cc:	078a                	slli	a5,a5,0x2
800084ce:	97ba                	add	a5,a5,a4
800084d0:	00279713          	slli	a4,a5,0x2
800084d4:	97ba                	add	a5,a5,a4
800084d6:	00279713          	slli	a4,a5,0x2
800084da:	97ba                	add	a5,a5,a4
800084dc:	078e                	slli	a5,a5,0x3
800084de:	893e                	mv	s2,a5
800084e0:	4981                	li	s3,0
800084e2:	5792                	lw	a5,36(sp)
800084e4:	874e                	mv	a4,s3
800084e6:	00e7ea63          	bltu	a5,a4,800084fa <.L22>
800084ea:	5792                	lw	a5,36(sp)
800084ec:	874e                	mv	a4,s3
800084ee:	02e79a63          	bne	a5,a4,80008522 <.L13>
800084f2:	5782                	lw	a5,32(sp)
800084f4:	874a                	mv	a4,s2
800084f6:	02e7f663          	bgeu	a5,a4,80008522 <.L13>

800084fa <.L22>:
            delta = (uint32_t)((div * osc * HPM_UART_BAUDRATE_SCALE) - tmp);
800084fa:	4772                	lw	a4,28(sp)
800084fc:	57b2                	lw	a5,44(sp)
800084fe:	02f70733          	mul	a4,a4,a5
80008502:	87ba                	mv	a5,a4
80008504:	078a                	slli	a5,a5,0x2
80008506:	97ba                	add	a5,a5,a4
80008508:	00279713          	slli	a4,a5,0x2
8000850c:	97ba                	add	a5,a5,a4
8000850e:	00279713          	slli	a4,a5,0x2
80008512:	97ba                	add	a5,a5,a4
80008514:	078e                	slli	a5,a5,0x3
80008516:	873e                	mv	a4,a5
80008518:	5782                	lw	a5,32(sp)
8000851a:	40f707b3          	sub	a5,a4,a5
8000851e:	d43e                	sw	a5,40(sp)
80008520:	a8b9                	j	8000857e <.L15>

80008522 <.L13>:
        } else if ((div * osc * HPM_UART_BAUDRATE_SCALE) < tmp) {
80008522:	4772                	lw	a4,28(sp)
80008524:	57b2                	lw	a5,44(sp)
80008526:	02f70733          	mul	a4,a4,a5
8000852a:	87ba                	mv	a5,a4
8000852c:	078a                	slli	a5,a5,0x2
8000852e:	97ba                	add	a5,a5,a4
80008530:	00279713          	slli	a4,a5,0x2
80008534:	97ba                	add	a5,a5,a4
80008536:	00279713          	slli	a4,a5,0x2
8000853a:	97ba                	add	a5,a5,a4
8000853c:	078e                	slli	a5,a5,0x3
8000853e:	8a3e                	mv	s4,a5
80008540:	4a81                	li	s5,0
80008542:	5792                	lw	a5,36(sp)
80008544:	8756                	mv	a4,s5
80008546:	00f76a63          	bltu	a4,a5,8000855a <.L23>
8000854a:	5792                	lw	a5,36(sp)
8000854c:	8756                	mv	a4,s5
8000854e:	02e79863          	bne	a5,a4,8000857e <.L15>
80008552:	5782                	lw	a5,32(sp)
80008554:	8752                	mv	a4,s4
80008556:	02f77463          	bgeu	a4,a5,8000857e <.L15>

8000855a <.L23>:
            delta = (uint32_t)(tmp - (div * osc * HPM_UART_BAUDRATE_SCALE));
8000855a:	5682                	lw	a3,32(sp)
8000855c:	4772                	lw	a4,28(sp)
8000855e:	57b2                	lw	a5,44(sp)
80008560:	02f70733          	mul	a4,a4,a5
80008564:	87ba                	mv	a5,a4
80008566:	078a                	slli	a5,a5,0x2
80008568:	97ba                	add	a5,a5,a4
8000856a:	00279713          	slli	a4,a5,0x2
8000856e:	97ba                	add	a5,a5,a4
80008570:	00279713          	slli	a4,a5,0x2
80008574:	97ba                	add	a5,a5,a4
80008576:	078e                	slli	a5,a5,0x3
80008578:	40f687b3          	sub	a5,a3,a5
8000857c:	d43e                	sw	a5,40(sp)

8000857e <.L15>:
        if (delta && (((delta * 100) / tmp) > HPM_UART_BAUDRATE_TOLERANCE)) {
8000857e:	57a2                	lw	a5,40(sp)
80008580:	cb95                	beqz	a5,800085b4 <.L17>
80008582:	5722                	lw	a4,40(sp)
80008584:	87ba                	mv	a5,a4
80008586:	078a                	slli	a5,a5,0x2
80008588:	97ba                	add	a5,a5,a4
8000858a:	00279713          	slli	a4,a5,0x2
8000858e:	97ba                	add	a5,a5,a4
80008590:	078a                	slli	a5,a5,0x2
80008592:	8c3e                	mv	s8,a5
80008594:	4c81                	li	s9,0
80008596:	5602                	lw	a2,32(sp)
80008598:	5692                	lw	a3,36(sp)
8000859a:	8562                	mv	a0,s8
8000859c:	85e6                	mv	a1,s9
8000859e:	424010ef          	jal	800099c2 <__udivdi3>
800085a2:	872a                	mv	a4,a0
800085a4:	87ae                	mv	a5,a1
800085a6:	86be                	mv	a3,a5
800085a8:	ee8d                	bnez	a3,800085e2 <.L25>
800085aa:	86be                	mv	a3,a5
800085ac:	e681                	bnez	a3,800085b4 <.L17>
800085ae:	478d                	li	a5,3
800085b0:	02e7e963          	bltu	a5,a4,800085e2 <.L25>

800085b4 <.L17>:
            *div_out = div;
800085b4:	47f2                	lw	a5,28(sp)
800085b6:	0807c733          	zext.h	a4,a5
800085ba:	4792                	lw	a5,4(sp)
800085bc:	00e79023          	sh	a4,0(a5) # 10000 <__FLASH_segment_used_size__+0x7fb8>
            *osc_out = (osc == HPM_UART_OSC_MAX) ? 0 : osc; /* osc == 0 in bitfield, oversample rate is 32 */
800085c0:	5732                	lw	a4,44(sp)
800085c2:	02000793          	li	a5,32
800085c6:	00f70663          	beq	a4,a5,800085d2 <.L19>
800085ca:	57b2                	lw	a5,44(sp)
800085cc:	0ff7f793          	zext.b	a5,a5
800085d0:	a011                	j	800085d4 <.L20>

800085d2 <.L19>:
800085d2:	4781                	li	a5,0

800085d4 <.L20>:
800085d4:	4702                	lw	a4,0(sp)
800085d6:	00f70023          	sb	a5,0(a4)
            return true;
800085da:	4785                	li	a5,1
800085dc:	a829                	j	800085f6 <.L8>

800085de <.L24>:
            continue;
800085de:	0001                	nop
800085e0:	a011                	j	800085e4 <.L12>

800085e2 <.L25>:
            continue;
800085e2:	0001                	nop

800085e4 <.L12>:
    for (osc = HPM_UART_OSC_MIN; osc <= UART_SOC_OVERSAMPLE_MAX; osc += 2) {
800085e4:	57b2                	lw	a5,44(sp)
800085e6:	0789                	addi	a5,a5,2
800085e8:	d63e                	sw	a5,44(sp)

800085ea <.L9>:
800085ea:	5732                	lw	a4,44(sp)
800085ec:	02000793          	li	a5,32
800085f0:	e6e7f2e3          	bgeu	a5,a4,80008454 <.L21>
    return false;
800085f4:	4781                	li	a5,0

800085f6 <.L8>:
}
800085f6:	853e                	mv	a0,a5
800085f8:	40f6                	lw	ra,92(sp)
800085fa:	4466                	lw	s0,88(sp)
800085fc:	44d6                	lw	s1,84(sp)
800085fe:	4946                	lw	s2,80(sp)
80008600:	49b6                	lw	s3,76(sp)
80008602:	4a26                	lw	s4,72(sp)
80008604:	4a96                	lw	s5,68(sp)
80008606:	4b06                	lw	s6,64(sp)
80008608:	5bf2                	lw	s7,60(sp)
8000860a:	5c62                	lw	s8,56(sp)
8000860c:	5cd2                	lw	s9,52(sp)
8000860e:	6125                	addi	sp,sp,96
80008610:	8082                	ret

Disassembly of section .text.uart_flush:

80008612 <uart_flush>:
{
80008612:	1101                	addi	sp,sp,-32
80008614:	c62a                	sw	a0,12(sp)
    uint32_t retry = 0;
80008616:	ce02                	sw	zero,28(sp)
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
80008618:	a811                	j	8000862c <.L60>

8000861a <.L63>:
        if (retry > HPM_UART_DRV_RETRY_COUNT) {
8000861a:	4772                	lw	a4,28(sp)
8000861c:	6785                	lui	a5,0x1
8000861e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80008622:	00e7eb63          	bltu	a5,a4,80008638 <.L66>
        retry++;
80008626:	47f2                	lw	a5,28(sp)
80008628:	0785                	addi	a5,a5,1
8000862a:	ce3e                	sw	a5,28(sp)

8000862c <.L60>:
    while (!(ptr->LSR & UART_LSR_TEMT_MASK)) {
8000862c:	47b2                	lw	a5,12(sp)
8000862e:	5bdc                	lw	a5,52(a5)
80008630:	0407f793          	andi	a5,a5,64
80008634:	d3fd                	beqz	a5,8000861a <.L63>
80008636:	a011                	j	8000863a <.L62>

80008638 <.L66>:
            break;
80008638:	0001                	nop

8000863a <.L62>:
    if (retry > HPM_UART_DRV_RETRY_COUNT) {
8000863a:	4772                	lw	a4,28(sp)
8000863c:	6785                	lui	a5,0x1
8000863e:	38878793          	addi	a5,a5,904 # 1388 <__NOR_CFG_OPTION_segment_size__+0x788>
80008642:	00e7f463          	bgeu	a5,a4,8000864a <.L64>
        return status_timeout;
80008646:	478d                	li	a5,3
80008648:	a011                	j	8000864c <.L65>

8000864a <.L64>:
    return status_success;
8000864a:	4781                	li	a5,0

8000864c <.L65>:
}
8000864c:	853e                	mv	a0,a5
8000864e:	6105                	addi	sp,sp,32
80008650:	8082                	ret

Disassembly of section .text.uart_init_rxline_idle_detection:

80008652 <uart_init_rxline_idle_detection>:
{
80008652:	1101                	addi	sp,sp,-32
80008654:	ce06                	sw	ra,28(sp)
80008656:	c62a                	sw	a0,12(sp)
80008658:	c42e                	sw	a1,8(sp)
    ptr->IDLE_CFG &= ~(UART_IDLE_CFG_RX_IDLE_EN_MASK
8000865a:	47b2                	lw	a5,12(sp)
8000865c:	43dc                	lw	a5,4(a5)
8000865e:	c007f713          	andi	a4,a5,-1024
80008662:	47b2                	lw	a5,12(sp)
80008664:	c3d8                	sw	a4,4(a5)
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80008666:	47b2                	lw	a5,12(sp)
80008668:	43d8                	lw	a4,4(a5)
8000866a:	00814783          	lbu	a5,8(sp)
8000866e:	07a2                	slli	a5,a5,0x8
80008670:	1007f793          	andi	a5,a5,256
                    | UART_IDLE_CFG_RX_IDLE_THR_SET(rxidle_config.threshold)
80008674:	00b14683          	lbu	a3,11(sp)
80008678:	8edd                	or	a3,a3,a5
                    | UART_IDLE_CFG_RX_IDLE_COND_SET(rxidle_config.idle_cond);
8000867a:	00a14783          	lbu	a5,10(sp)
8000867e:	07a6                	slli	a5,a5,0x9
80008680:	2007f793          	andi	a5,a5,512
80008684:	8fd5                	or	a5,a5,a3
    ptr->IDLE_CFG |= UART_IDLE_CFG_RX_IDLE_EN_SET(rxidle_config.detect_enable)
80008686:	8f5d                	or	a4,a4,a5
80008688:	47b2                	lw	a5,12(sp)
8000868a:	c3d8                	sw	a4,4(a5)
    if (rxidle_config.detect_irq_enable) {
8000868c:	00914783          	lbu	a5,9(sp)
80008690:	c791                	beqz	a5,8000869c <.L93>
        uart_enable_irq(ptr, uart_intr_rx_line_idle);
80008692:	800005b7          	lui	a1,0x80000
80008696:	4532                	lw	a0,12(sp)
80008698:	31ad                	jal	80008302 <uart_enable_irq>
8000869a:	a029                	j	800086a4 <.L94>

8000869c <.L93>:
        uart_disable_irq(ptr, uart_intr_rx_line_idle);
8000869c:	800005b7          	lui	a1,0x80000
800086a0:	4532                	lw	a0,12(sp)
800086a2:	3191                	jal	800082e6 <uart_disable_irq>

800086a4 <.L94>:
    return status_success;
800086a4:	4781                	li	a5,0
}
800086a6:	853e                	mv	a0,a5
800086a8:	40f2                	lw	ra,28(sp)
800086aa:	6105                	addi	sp,sp,32
800086ac:	8082                	ret

Disassembly of section .text.write_pmp_cfg:

800086ae <write_pmp_cfg>:
{
800086ae:	1141                	addi	sp,sp,-16
800086b0:	c62a                	sw	a0,12(sp)
800086b2:	c42e                	sw	a1,8(sp)
    switch (idx) {
800086b4:	4722                	lw	a4,8(sp)
800086b6:	478d                	li	a5,3
800086b8:	04f70163          	beq	a4,a5,800086fa <.L11>
800086bc:	4722                	lw	a4,8(sp)
800086be:	478d                	li	a5,3
800086c0:	04e7e163          	bltu	a5,a4,80008702 <.L17>
800086c4:	4722                	lw	a4,8(sp)
800086c6:	4789                	li	a5,2
800086c8:	02f70563          	beq	a4,a5,800086f2 <.L13>
800086cc:	4722                	lw	a4,8(sp)
800086ce:	4789                	li	a5,2
800086d0:	02e7e963          	bltu	a5,a4,80008702 <.L17>
800086d4:	47a2                	lw	a5,8(sp)
800086d6:	c791                	beqz	a5,800086e2 <.L14>
800086d8:	4722                	lw	a4,8(sp)
800086da:	4785                	li	a5,1
800086dc:	00f70763          	beq	a4,a5,800086ea <.L15>
        break;
800086e0:	a00d                	j	80008702 <.L17>

800086e2 <.L14>:
        write_csr(CSR_PMPCFG0, value);
800086e2:	47b2                	lw	a5,12(sp)
800086e4:	3a079073          	csrw	pmpcfg0,a5
        break;
800086e8:	a831                	j	80008704 <.L16>

800086ea <.L15>:
        write_csr(CSR_PMPCFG1, value);
800086ea:	47b2                	lw	a5,12(sp)
800086ec:	3a179073          	csrw	pmpcfg1,a5
        break;
800086f0:	a811                	j	80008704 <.L16>

800086f2 <.L13>:
        write_csr(CSR_PMPCFG2, value);
800086f2:	47b2                	lw	a5,12(sp)
800086f4:	3a279073          	csrw	pmpcfg2,a5
        break;
800086f8:	a031                	j	80008704 <.L16>

800086fa <.L11>:
        write_csr(CSR_PMPCFG3, value);
800086fa:	47b2                	lw	a5,12(sp)
800086fc:	3a379073          	csrw	pmpcfg3,a5
        break;
80008700:	a011                	j	80008704 <.L16>

80008702 <.L17>:
        break;
80008702:	0001                	nop

80008704 <.L16>:
}
80008704:	0001                	nop
80008706:	0141                	addi	sp,sp,16
80008708:	8082                	ret

Disassembly of section .text.write_pma_cfg:

8000870a <write_pma_cfg>:
{
8000870a:	1141                	addi	sp,sp,-16
8000870c:	c62a                	sw	a0,12(sp)
8000870e:	c42e                	sw	a1,8(sp)
    switch (idx) {
80008710:	4722                	lw	a4,8(sp)
80008712:	478d                	li	a5,3
80008714:	04f70163          	beq	a4,a5,80008756 <.L82>
80008718:	4722                	lw	a4,8(sp)
8000871a:	478d                	li	a5,3
8000871c:	04e7e163          	bltu	a5,a4,8000875e <.L88>
80008720:	4722                	lw	a4,8(sp)
80008722:	4789                	li	a5,2
80008724:	02f70563          	beq	a4,a5,8000874e <.L84>
80008728:	4722                	lw	a4,8(sp)
8000872a:	4789                	li	a5,2
8000872c:	02e7e963          	bltu	a5,a4,8000875e <.L88>
80008730:	47a2                	lw	a5,8(sp)
80008732:	c791                	beqz	a5,8000873e <.L85>
80008734:	4722                	lw	a4,8(sp)
80008736:	4785                	li	a5,1
80008738:	00f70763          	beq	a4,a5,80008746 <.L86>
        break;
8000873c:	a00d                	j	8000875e <.L88>

8000873e <.L85>:
        write_csr(CSR_PMACFG0, value);
8000873e:	47b2                	lw	a5,12(sp)
80008740:	bc079073          	csrw	0xbc0,a5
        break;
80008744:	a831                	j	80008760 <.L87>

80008746 <.L86>:
        write_csr(CSR_PMACFG1, value);
80008746:	47b2                	lw	a5,12(sp)
80008748:	bc179073          	csrw	0xbc1,a5
        break;
8000874c:	a811                	j	80008760 <.L87>

8000874e <.L84>:
        write_csr(CSR_PMACFG2, value);
8000874e:	47b2                	lw	a5,12(sp)
80008750:	bc279073          	csrw	0xbc2,a5
        break;
80008754:	a031                	j	80008760 <.L87>

80008756 <.L82>:
        write_csr(CSR_PMACFG3, value);
80008756:	47b2                	lw	a5,12(sp)
80008758:	bc379073          	csrw	0xbc3,a5
        break;
8000875c:	a011                	j	80008760 <.L87>

8000875e <.L88>:
        break;
8000875e:	0001                	nop

80008760 <.L87>:
}
80008760:	0001                	nop
80008762:	0141                	addi	sp,sp,16
80008764:	8082                	ret

Disassembly of section .text.pmp_config:

80008766 <pmp_config>:

    return status;
}

hpm_stat_t pmp_config(const pmp_entry_t *entry, uint32_t num_of_entries)
{
80008766:	7139                	addi	sp,sp,-64
80008768:	de06                	sw	ra,60(sp)
8000876a:	c62a                	sw	a0,12(sp)
8000876c:	c42e                	sw	a1,8(sp)
    hpm_stat_t status = status_invalid_argument;
8000876e:	4789                	li	a5,2
80008770:	d63e                	sw	a5,44(sp)
    do {
        HPM_BREAK_IF((entry == NULL) || (num_of_entries < 1U) || (num_of_entries > PMP_ENTRY_MAX));
80008772:	47b2                	lw	a5,12(sp)
80008774:	0e078463          	beqz	a5,8000885c <.L142>
80008778:	47a2                	lw	a5,8(sp)
8000877a:	c3ed                	beqz	a5,8000885c <.L142>
8000877c:	4722                	lw	a4,8(sp)
8000877e:	47c1                	li	a5,16
80008780:	0ce7ee63          	bltu	a5,a4,8000885c <.L142>

        status = status_success;
80008784:	d602                	sw	zero,44(sp)

80008786 <.LBB47>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
80008786:	d402                	sw	zero,40(sp)
80008788:	a0d1                	j	8000884c <.L143>

8000878a <.L146>:
            uint32_t idx = i / 4;
8000878a:	57a2                	lw	a5,40(sp)
8000878c:	8389                	srli	a5,a5,0x2
8000878e:	d23e                	sw	a5,36(sp)
            uint32_t offset = (i * 8) & 0x1F;
80008790:	57a2                	lw	a5,40(sp)
80008792:	078e                	slli	a5,a5,0x3
80008794:	8be1                	andi	a5,a5,24
80008796:	d03e                	sw	a5,32(sp)
            uint32_t pmp_cfg = read_pmp_cfg(idx);
80008798:	5512                	lw	a0,36(sp)
8000879a:	a23fc0ef          	jal	800051bc <read_pmp_cfg>
8000879e:	ce2a                	sw	a0,28(sp)

            /* Check if the PMP entry is locked */
            uint32_t pmpi_cfg = (pmp_cfg & (0xFFUL << offset)) >> offset;
800087a0:	5782                	lw	a5,32(sp)
800087a2:	0ff00713          	li	a4,255
800087a6:	00f71733          	sll	a4,a4,a5
800087aa:	47f2                	lw	a5,28(sp)
800087ac:	8f7d                	and	a4,a4,a5
800087ae:	5782                	lw	a5,32(sp)
800087b0:	00f757b3          	srl	a5,a4,a5
800087b4:	cc3e                	sw	a5,24(sp)
            if ((pmpi_cfg & PMP_REG_LOCK_MASK) != 0) {
800087b6:	47e2                	lw	a5,24(sp)
800087b8:	0807f793          	andi	a5,a5,128
800087bc:	c781                	beqz	a5,800087c4 <.L144>
                status = status_fail;
800087be:	4785                	li	a5,1
800087c0:	d63e                	sw	a5,44(sp)
                break;
800087c2:	a849                	j	80008854 <.L145>

800087c4 <.L144>:
            }

            pmp_cfg &= ~(0xFFUL << offset);
800087c4:	5782                	lw	a5,32(sp)
800087c6:	0ff00713          	li	a4,255
800087ca:	00f717b3          	sll	a5,a4,a5
800087ce:	fff7c793          	not	a5,a5
800087d2:	4772                	lw	a4,28(sp)
800087d4:	8ff9                	and	a5,a5,a4
800087d6:	ce3e                	sw	a5,28(sp)
            pmp_cfg |= ((uint32_t)entry->pmp_cfg.val) << offset;
800087d8:	47b2                	lw	a5,12(sp)
800087da:	0007c783          	lbu	a5,0(a5)
800087de:	873e                	mv	a4,a5
800087e0:	5782                	lw	a5,32(sp)
800087e2:	00f717b3          	sll	a5,a4,a5
800087e6:	4772                	lw	a4,28(sp)
800087e8:	8fd9                	or	a5,a5,a4
800087ea:	ce3e                	sw	a5,28(sp)
            write_pmp_addr(entry->pmp_addr, i);
800087ec:	47b2                	lw	a5,12(sp)
800087ee:	43dc                	lw	a5,4(a5)
800087f0:	55a2                	lw	a1,40(sp)
800087f2:	853e                	mv	a0,a5
800087f4:	a37fc0ef          	jal	8000522a <write_pmp_addr>
            write_pmp_cfg(pmp_cfg, idx);
800087f8:	5592                	lw	a1,36(sp)
800087fa:	4572                	lw	a0,28(sp)
800087fc:	3d4d                	jal	800086ae <write_pmp_cfg>
#if (!defined(PMP_SUPPORT_PMA)) || (defined(PMP_SUPPORT_PMA) && (PMP_SUPPORT_PMA == 1))
            uint32_t pma_cfg = read_pma_cfg(idx);
800087fe:	5512                	lw	a0,36(sp)
80008800:	ad5fc0ef          	jal	800052d4 <read_pma_cfg>
80008804:	ca2a                	sw	a0,20(sp)
            pma_cfg &= ~(0xFFUL << offset);
80008806:	5782                	lw	a5,32(sp)
80008808:	0ff00713          	li	a4,255
8000880c:	00f717b3          	sll	a5,a4,a5
80008810:	fff7c793          	not	a5,a5
80008814:	4752                	lw	a4,20(sp)
80008816:	8ff9                	and	a5,a5,a4
80008818:	ca3e                	sw	a5,20(sp)
            pma_cfg |= ((uint32_t)entry->pma_cfg.val) << offset;
8000881a:	47b2                	lw	a5,12(sp)
8000881c:	0087c783          	lbu	a5,8(a5)
80008820:	873e                	mv	a4,a5
80008822:	5782                	lw	a5,32(sp)
80008824:	00f717b3          	sll	a5,a4,a5
80008828:	4752                	lw	a4,20(sp)
8000882a:	8fd9                	or	a5,a5,a4
8000882c:	ca3e                	sw	a5,20(sp)
            write_pma_cfg(pma_cfg, idx);
8000882e:	5592                	lw	a1,36(sp)
80008830:	4552                	lw	a0,20(sp)
80008832:	3de1                	jal	8000870a <write_pma_cfg>
            write_pma_addr(entry->pma_addr, i);
80008834:	47b2                	lw	a5,12(sp)
80008836:	47dc                	lw	a5,12(a5)
80008838:	55a2                	lw	a1,40(sp)
8000883a:	853e                	mv	a0,a5
8000883c:	b07fc0ef          	jal	80005342 <write_pma_addr>
#endif
            ++entry;
80008840:	47b2                	lw	a5,12(sp)
80008842:	07c1                	addi	a5,a5,16
80008844:	c63e                	sw	a5,12(sp)

80008846 <.LBE48>:
        for (uint32_t i = 0; i < num_of_entries; i++) {
80008846:	57a2                	lw	a5,40(sp)
80008848:	0785                	addi	a5,a5,1
8000884a:	d43e                	sw	a5,40(sp)

8000884c <.L143>:
8000884c:	5722                	lw	a4,40(sp)
8000884e:	47a2                	lw	a5,8(sp)
80008850:	f2f76de3          	bltu	a4,a5,8000878a <.L146>

80008854 <.L145>:
        }

        /* Only call fencei if all entries were configured successfully */
        if (status == status_success) {
80008854:	57b2                	lw	a5,44(sp)
80008856:	e399                	bnez	a5,8000885c <.L142>
            fencei();
80008858:	0000100f          	fence.i

8000885c <.L142>:
        }

    } while (false);

    return status;
8000885c:	57b2                	lw	a5,44(sp)
}
8000885e:	853e                	mv	a0,a5
80008860:	50f2                	lw	ra,60(sp)
80008862:	6121                	addi	sp,sp,64
80008864:	8082                	ret

Disassembly of section .text.pwmv2_shadow_register_lock:

80008866 <pwmv2_shadow_register_lock>:
{
80008866:	1141                	addi	sp,sp,-16
80008868:	c62a                	sw	a0,12(sp)
    pwm_x->WORK_CTRL1 |= PWMV2_WORK_CTRL1_SHADOW_LOCK_MASK;
8000886a:	47b2                	lw	a5,12(sp)
8000886c:	5ff8                	lw	a4,124(a5)
8000886e:	800007b7          	lui	a5,0x80000
80008872:	8f5d                	or	a4,a4,a5
80008874:	47b2                	lw	a5,12(sp)
80008876:	dff8                	sw	a4,124(a5)
}
80008878:	0001                	nop
8000887a:	0141                	addi	sp,sp,16
8000887c:	8082                	ret

Disassembly of section .text.pwmv2_set_shadow_val:

8000887e <pwmv2_set_shadow_val>:
{
8000887e:	1141                	addi	sp,sp,-16
80008880:	c62a                	sw	a0,12(sp)
80008882:	87ae                	mv	a5,a1
80008884:	c232                	sw	a2,4(sp)
80008886:	00f105a3          	sb	a5,11(sp)
8000888a:	87b6                	mv	a5,a3
8000888c:	00f10523          	sb	a5,10(sp)
80008890:	87ba                	mv	a5,a4
80008892:	00f104a3          	sb	a5,9(sp)
    pwm_x->SHADOW_VAL[index] = PWMV2_SHADOW_VAL_VALUE_SET(((value << 8) | (enable_half_cycle << 7) | (high_resolution_tick)));
80008896:	4792                	lw	a5,4(sp)
80008898:	00879713          	slli	a4,a5,0x8
8000889c:	00914783          	lbu	a5,9(sp)
800088a0:	079e                	slli	a5,a5,0x7
800088a2:	00f766b3          	or	a3,a4,a5
800088a6:	00a14703          	lbu	a4,10(sp)
800088aa:	00b14783          	lbu	a5,11(sp)
800088ae:	8f55                	or	a4,a4,a3
800088b0:	46b2                	lw	a3,12(sp)
800088b2:	078a                	slli	a5,a5,0x2
800088b4:	97b6                	add	a5,a5,a3
800088b6:	c798                	sw	a4,8(a5)
}
800088b8:	0001                	nop
800088ba:	0141                	addi	sp,sp,16
800088bc:	8082                	ret

Disassembly of section .text.pwmv2_set_dead_area_hrpwm:

800088be <pwmv2_set_dead_area_hrpwm>:
{
800088be:	1141                	addi	sp,sp,-16
800088c0:	c62a                	sw	a0,12(sp)
800088c2:	87ae                	mv	a5,a1
800088c4:	8736                	mv	a4,a3
800088c6:	00f105a3          	sb	a5,11(sp)
800088ca:	87b2                	mv	a5,a2
800088cc:	00f11423          	sh	a5,8(sp)
800088d0:	87ba                	mv	a5,a4
800088d2:	00f10523          	sb	a5,10(sp)
    pwm_x->PWM[chn].DEAD_AREA = PWMV2_PWM_DEAD_AREA_DEAD_AREA_SET(((uint32_t)dead_cycle << 8) | dead_hrpwm);
800088d6:	00815783          	lhu	a5,8(sp)
800088da:	00879713          	slli	a4,a5,0x8
800088de:	00a14783          	lbu	a5,10(sp)
800088e2:	00f766b3          	or	a3,a4,a5
800088e6:	00b14783          	lbu	a5,11(sp)
800088ea:	01000737          	lui	a4,0x1000
800088ee:	177d                	addi	a4,a4,-1 # ffffff <__FLASH_segment_size__+0x2fff>
800088f0:	8f75                	and	a4,a4,a3
800088f2:	46b2                	lw	a3,12(sp)
800088f4:	07c1                	addi	a5,a5,16 # 80000010 <_extram_size+0x7e000010>
800088f6:	0792                	slli	a5,a5,0x4
800088f8:	97b6                	add	a5,a5,a3
800088fa:	c798                	sw	a4,8(a5)
}
800088fc:	0001                	nop
800088fe:	0141                	addi	sp,sp,16
80008900:	8082                	ret

Disassembly of section .text.pwmv2_deinit:

80008902 <pwmv2_deinit>:
{
80008902:	1101                	addi	sp,sp,-32
80008904:	c62a                	sw	a0,12(sp)
    pwm_x->IRQ_EN_CMP = 0;
80008906:	47b2                	lw	a5,12(sp)
80008908:	4207a823          	sw	zero,1072(a5)
    pwm_x->IRQ_EN_RELOAD = 0;
8000890c:	47b2                	lw	a5,12(sp)
8000890e:	4207aa23          	sw	zero,1076(a5)
    pwm_x->IRQ_EN_CAP_POS = 0;
80008912:	47b2                	lw	a5,12(sp)
80008914:	4207ac23          	sw	zero,1080(a5)
    pwm_x->IRQ_EN_CAP_NEG = 0;
80008918:	47b2                	lw	a5,12(sp)
8000891a:	4207ae23          	sw	zero,1084(a5)
    pwm_x->IRQ_EN_FAULT = 0;
8000891e:	47b2                	lw	a5,12(sp)
80008920:	4407a023          	sw	zero,1088(a5)
    pwm_x->IRQ_EN_BURSTEND = 0;
80008924:	47b2                	lw	a5,12(sp)
80008926:	4407a223          	sw	zero,1092(a5)
    pwm_x->IRQ_EN = 0;
8000892a:	47b2                	lw	a5,12(sp)
8000892c:	4007a223          	sw	zero,1028(a5)
    pwm_x->DMA_EN = 0;
80008930:	47b2                	lw	a5,12(sp)
80008932:	4807a023          	sw	zero,1152(a5)
    pwm_x->IRQ_STS = pwm_x->IRQ_STS;
80008936:	47b2                	lw	a5,12(sp)
80008938:	4007a703          	lw	a4,1024(a5)
8000893c:	47b2                	lw	a5,12(sp)
8000893e:	40e7a023          	sw	a4,1024(a5)
    pwm_x->IRQ_STS_CMP = pwm_x->IRQ_STS_CMP;
80008942:	47b2                	lw	a5,12(sp)
80008944:	4107a703          	lw	a4,1040(a5)
80008948:	47b2                	lw	a5,12(sp)
8000894a:	40e7a823          	sw	a4,1040(a5)
    pwm_x->IRQ_STS_RELOAD = pwm_x->IRQ_STS_RELOAD;
8000894e:	47b2                	lw	a5,12(sp)
80008950:	4147a703          	lw	a4,1044(a5)
80008954:	47b2                	lw	a5,12(sp)
80008956:	40e7aa23          	sw	a4,1044(a5)
    pwm_x->IRQ_STS_CAP_POS = pwm_x->IRQ_STS_CAP_POS;
8000895a:	47b2                	lw	a5,12(sp)
8000895c:	4187a703          	lw	a4,1048(a5)
80008960:	47b2                	lw	a5,12(sp)
80008962:	40e7ac23          	sw	a4,1048(a5)
    pwm_x->IRQ_STS_CAP_NEG = pwm_x->IRQ_STS_CAP_NEG;
80008966:	47b2                	lw	a5,12(sp)
80008968:	41c7a703          	lw	a4,1052(a5)
8000896c:	47b2                	lw	a5,12(sp)
8000896e:	40e7ae23          	sw	a4,1052(a5)
    pwm_x->IRQ_STS_FAULT = pwm_x->IRQ_STS_FAULT;
80008972:	47b2                	lw	a5,12(sp)
80008974:	4207a703          	lw	a4,1056(a5)
80008978:	47b2                	lw	a5,12(sp)
8000897a:	42e7a023          	sw	a4,1056(a5)
    pwm_x->IRQ_STS_BURSTEND = pwm_x->IRQ_STS_BURSTEND;
8000897e:	47b2                	lw	a5,12(sp)
80008980:	4247a703          	lw	a4,1060(a5)
80008984:	47b2                	lw	a5,12(sp)
80008986:	42e7a223          	sw	a4,1060(a5)
    pwm_x->GLB_CTRL = 0;
8000898a:	47b2                	lw	a5,12(sp)
8000898c:	1e07a823          	sw	zero,496(a5)
    pwm_x->GLB_CTRL2 = 0;
80008990:	47b2                	lw	a5,12(sp)
80008992:	1e07aa23          	sw	zero,500(a5)
    pwm_x->CNT_GLBCFG = 0;
80008996:	47b2                	lw	a5,12(sp)
80008998:	5407a023          	sw	zero,1344(a5)
    pwm_x->CNT_GLBCFG |= PWMV2_CNT_GLBCFG_TIMER_RESET_MASK;
8000899c:	47b2                	lw	a5,12(sp)
8000899e:	5407a703          	lw	a4,1344(a5)
800089a2:	6785                	lui	a5,0x1
800089a4:	f0078793          	addi	a5,a5,-256 # f00 <__NOR_CFG_OPTION_segment_size__+0x300>
800089a8:	8f5d                	or	a4,a4,a5
800089aa:	47b2                	lw	a5,12(sp)
800089ac:	54e7a023          	sw	a4,1344(a5)

800089b0 <.LBB2>:
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
800089b0:	00010fa3          	sb	zero,31(sp)
800089b4:	a839                	j	800089d2 <.L12>

800089b6 <.L13>:
        pwm_x->CMP[i].CFG = 0;
800089b6:	01f14783          	lbu	a5,31(sp)
800089ba:	4732                	lw	a4,12(sp)
800089bc:	08078793          	addi	a5,a5,128
800089c0:	0792                	slli	a5,a5,0x4
800089c2:	97ba                	add	a5,a5,a4
800089c4:	0007a023          	sw	zero,0(a5)
    for (uint8_t i = 0; i < PWM_SOC_CMP_MAX_COUNT; i++) {
800089c8:	01f14783          	lbu	a5,31(sp)
800089cc:	0785                	addi	a5,a5,1
800089ce:	00f10fa3          	sb	a5,31(sp)

800089d2 <.L12>:
800089d2:	01f14703          	lbu	a4,31(sp)
800089d6:	47dd                	li	a5,23
800089d8:	fce7ffe3          	bgeu	a5,a4,800089b6 <.L13>

800089dc <.LBB3>:
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
800089dc:	00010f23          	sb	zero,30(sp)
800089e0:	a83d                	j	80008a1e <.L14>

800089e2 <.L15>:
        pwm_x->PWM[i].CFG0 = 0;
800089e2:	01e14783          	lbu	a5,30(sp)
800089e6:	4732                	lw	a4,12(sp)
800089e8:	07c1                	addi	a5,a5,16
800089ea:	0792                	slli	a5,a5,0x4
800089ec:	97ba                	add	a5,a5,a4
800089ee:	0007a023          	sw	zero,0(a5)
        pwm_x->PWM[i].CFG1 = PWMV2_PWM_CFG1_FORCE_TIME_SET(pwm_force_none);
800089f2:	01e14783          	lbu	a5,30(sp)
800089f6:	4732                	lw	a4,12(sp)
800089f8:	07c1                	addi	a5,a5,16
800089fa:	0792                	slli	a5,a5,0x4
800089fc:	97ba                	add	a5,a5,a4
800089fe:	00030737          	lui	a4,0x30
80008a02:	c3d8                	sw	a4,4(a5)
        pwm_x->PWM[i].DEAD_AREA = 0;
80008a04:	01e14783          	lbu	a5,30(sp)
80008a08:	4732                	lw	a4,12(sp)
80008a0a:	07c1                	addi	a5,a5,16
80008a0c:	0792                	slli	a5,a5,0x4
80008a0e:	97ba                	add	a5,a5,a4
80008a10:	0007a423          	sw	zero,8(a5)
    for (uint8_t i = 0; i < PWM_SOC_OUTPUT_TO_PWM_MAX_COUNT; i++) {
80008a14:	01e14783          	lbu	a5,30(sp)
80008a18:	0785                	addi	a5,a5,1
80008a1a:	00f10f23          	sb	a5,30(sp)

80008a1e <.L14>:
80008a1e:	01e14703          	lbu	a4,30(sp)
80008a22:	479d                	li	a5,7
80008a24:	fae7ffe3          	bgeu	a5,a4,800089e2 <.L15>

80008a28 <.LBB4>:
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
80008a28:	00010ea3          	sb	zero,29(sp)
80008a2c:	a805                	j	80008a5c <.L16>

80008a2e <.L17>:
        pwm_x->CAL[i].CFG0 = 0;
80008a2e:	01d14783          	lbu	a5,29(sp)
80008a32:	4732                	lw	a4,12(sp)
80008a34:	06078793          	addi	a5,a5,96
80008a38:	0792                	slli	a5,a5,0x4
80008a3a:	97ba                	add	a5,a5,a4
80008a3c:	0007a023          	sw	zero,0(a5)
        pwm_x->CAL[i].CFG1 = 0;
80008a40:	01d14783          	lbu	a5,29(sp)
80008a44:	4732                	lw	a4,12(sp)
80008a46:	06078793          	addi	a5,a5,96
80008a4a:	0792                	slli	a5,a5,0x4
80008a4c:	97ba                	add	a5,a5,a4
80008a4e:	0007a223          	sw	zero,4(a5)
    for (uint8_t i = 0; i < PWM_SOC_CALCULATE_MAX_COUNT; i++) {
80008a52:	01d14783          	lbu	a5,29(sp)
80008a56:	0785                	addi	a5,a5,1
80008a58:	00f10ea3          	sb	a5,29(sp)

80008a5c <.L16>:
80008a5c:	01d14703          	lbu	a4,29(sp)
80008a60:	47bd                	li	a5,15
80008a62:	fce7f6e3          	bgeu	a5,a4,80008a2e <.L17>

80008a66 <.LBE4>:
}
80008a66:	0001                	nop
80008a68:	0001                	nop
80008a6a:	6105                	addi	sp,sp,32
80008a6c:	8082                	ret

Disassembly of section .text.pwmv2_config_cmp:

80008a6e <pwmv2_config_cmp>:
{
80008a6e:	1101                	addi	sp,sp,-32
80008a70:	ce06                	sw	ra,28(sp)
80008a72:	c62a                	sw	a0,12(sp)
80008a74:	87ae                	mv	a5,a1
80008a76:	c232                	sw	a2,4(sp)
80008a78:	00f105a3          	sb	a5,11(sp)
    pwmv2_select_cmp_source(pwm_x, index, config->cmp_source, config->cmp_source_index);
80008a7c:	4792                	lw	a5,4(sp)
80008a7e:	0067c703          	lbu	a4,6(a5)
80008a82:	4792                	lw	a5,4(sp)
80008a84:	0087c683          	lbu	a3,8(a5)
80008a88:	00b14783          	lbu	a5,11(sp)
80008a8c:	863a                	mv	a2,a4
80008a8e:	85be                	mv	a1,a5
80008a90:	4532                	lw	a0,12(sp)
80008a92:	a15fc0ef          	jal	800054a6 <pwmv2_select_cmp_source>
    pwmv2_cmp_update_trig_time(pwm_x, index, config->update_trigger);
80008a96:	4792                	lw	a5,4(sp)
80008a98:	00a7c703          	lbu	a4,10(a5)
80008a9c:	00b14783          	lbu	a5,11(sp)
80008aa0:	863a                	mv	a2,a4
80008aa2:	85be                	mv	a1,a5
80008aa4:	4532                	lw	a0,12(sp)
80008aa6:	9affc0ef          	jal	80005454 <pwmv2_cmp_update_trig_time>
    if (config->update_trigger == pwm_shadow_register_update_on_trigmux) {
80008aaa:	4792                	lw	a5,4(sp)
80008aac:	00a7c703          	lbu	a4,10(a5)
80008ab0:	478d                	li	a5,3
80008ab2:	00f71c63          	bne	a4,a5,80008aca <.L19>
        pwmv2_select_cmp_trigmux(pwm_x, index, config->update_trigger_index);
80008ab6:	4792                	lw	a5,4(sp)
80008ab8:	00b7c703          	lbu	a4,11(a5)
80008abc:	00b14783          	lbu	a5,11(sp)
80008ac0:	863a                	mv	a2,a4
80008ac2:	85be                	mv	a1,a5
80008ac4:	4532                	lw	a0,12(sp)
80008ac6:	93dfc0ef          	jal	80005402 <pwmv2_select_cmp_trigmux>

80008aca <.L19>:
    if (index >= PWM_CMP_UNABLE_OUTPUT_INDEX) {
80008aca:	00b14703          	lbu	a4,11(sp)
80008ace:	47bd                	li	a5,15
80008ad0:	00e7fc63          	bgeu	a5,a4,80008ae8 <.L20>
        pwmv2_cmp_select_counter(pwm_x, index, config->cmp_source_index);
80008ad4:	4792                	lw	a5,4(sp)
80008ad6:	0087c703          	lbu	a4,8(a5)
80008ada:	00b14783          	lbu	a5,11(sp)
80008ade:	863a                	mv	a2,a4
80008ae0:	85be                	mv	a1,a5
80008ae2:	4532                	lw	a0,12(sp)
80008ae4:	a21fc0ef          	jal	80005504 <pwmv2_cmp_select_counter>

80008ae8 <.L20>:
    if (config->cmp_source == cmp_value_from_shadow_val) {
80008ae8:	4792                	lw	a5,4(sp)
80008aea:	0067c783          	lbu	a5,6(a5)
80008aee:	e7a9                	bnez	a5,80008b38 <.L24>
        pwmv2_shadow_register_unlock(pwm_x);
80008af0:	4532                	lw	a0,12(sp)
80008af2:	8fbfc0ef          	jal	800053ec <pwmv2_shadow_register_unlock>
        if (config->enable_hrcmp) {
80008af6:	4792                	lw	a5,4(sp)
80008af8:	0057c783          	lbu	a5,5(a5)
80008afc:	c385                	beqz	a5,80008b1c <.L22>
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, config->hrcmp, config->enable_half_cmp);
80008afe:	4792                	lw	a5,4(sp)
80008b00:	0087c583          	lbu	a1,8(a5)
80008b04:	4792                	lw	a5,4(sp)
80008b06:	4390                	lw	a2,0(a5)
80008b08:	4792                	lw	a5,4(sp)
80008b0a:	00c7c683          	lbu	a3,12(a5)
80008b0e:	4792                	lw	a5,4(sp)
80008b10:	0047c783          	lbu	a5,4(a5)
80008b14:	873e                	mv	a4,a5
80008b16:	4532                	lw	a0,12(sp)
80008b18:	339d                	jal	8000887e <pwmv2_set_shadow_val>
80008b1a:	a829                	j	80008b34 <.L23>

80008b1c <.L22>:
            pwmv2_set_shadow_val(pwm_x, config->cmp_source_index, config->cmp, 0, config->enable_half_cmp);
80008b1c:	4792                	lw	a5,4(sp)
80008b1e:	0087c583          	lbu	a1,8(a5)
80008b22:	4792                	lw	a5,4(sp)
80008b24:	4390                	lw	a2,0(a5)
80008b26:	4792                	lw	a5,4(sp)
80008b28:	0047c783          	lbu	a5,4(a5)
80008b2c:	873e                	mv	a4,a5
80008b2e:	4681                	li	a3,0
80008b30:	4532                	lw	a0,12(sp)
80008b32:	33b1                	jal	8000887e <pwmv2_set_shadow_val>

80008b34 <.L23>:
        pwmv2_shadow_register_lock(pwm_x);
80008b34:	4532                	lw	a0,12(sp)
80008b36:	3b05                	jal	80008866 <pwmv2_shadow_register_lock>

80008b38 <.L24>:
}
80008b38:	0001                	nop
80008b3a:	40f2                	lw	ra,28(sp)
80008b3c:	6105                	addi	sp,sp,32
80008b3e:	8082                	ret

Disassembly of section .text.pwmv2_setup_waveform_in_pair:

80008b40 <pwmv2_setup_waveform_in_pair>:
}

hpm_stat_t pwmv2_setup_waveform_in_pair(PWMV2_Type *pwm_x, pwm_channel_t chn,
                        pwmv2_pair_config_t *pwm_pair_config, uint8_t cmp_start_index,
                        pwmv2_cmp_config_t *cmp, uint8_t cmp_num)
{
80008b40:	7179                	addi	sp,sp,-48
80008b42:	d606                	sw	ra,44(sp)
80008b44:	c62a                	sw	a0,12(sp)
80008b46:	c232                	sw	a2,4(sp)
80008b48:	c03a                	sw	a4,0(sp)
80008b4a:	873e                	mv	a4,a5
80008b4c:	87ae                	mv	a5,a1
80008b4e:	00f105a3          	sb	a5,11(sp)
80008b52:	87b6                	mv	a5,a3
80008b54:	00f10523          	sb	a5,10(sp)
80008b58:	87ba                	mv	a5,a4
80008b5a:	00f104a3          	sb	a5,9(sp)
    uint8_t i;

    for (i =  0; i < cmp_num; i++) {
80008b5e:	00010fa3          	sb	zero,31(sp)
80008b62:	a03d                	j	80008b90 <.L34>

80008b64 <.L35>:
        pwmv2_config_cmp(pwm_x, cmp_start_index + i, &cmp[i]);
80008b64:	00a14783          	lbu	a5,10(sp)
80008b68:	873e                	mv	a4,a5
80008b6a:	01f14783          	lbu	a5,31(sp)
80008b6e:	97ba                	add	a5,a5,a4
80008b70:	0ff7f693          	zext.b	a3,a5
80008b74:	01f14783          	lbu	a5,31(sp)
80008b78:	0792                	slli	a5,a5,0x4
80008b7a:	4702                	lw	a4,0(sp)
80008b7c:	97ba                	add	a5,a5,a4
80008b7e:	863e                	mv	a2,a5
80008b80:	85b6                	mv	a1,a3
80008b82:	4532                	lw	a0,12(sp)
80008b84:	35ed                	jal	80008a6e <pwmv2_config_cmp>
    for (i =  0; i < cmp_num; i++) {
80008b86:	01f14783          	lbu	a5,31(sp)
80008b8a:	0785                	addi	a5,a5,1
80008b8c:	00f10fa3          	sb	a5,31(sp)

80008b90 <.L34>:
80008b90:	01f14703          	lbu	a4,31(sp)
80008b94:	00914783          	lbu	a5,9(sp)
80008b98:	fcf766e3          	bltu	a4,a5,80008b64 <.L35>
    }
    pwmv2_config_pwm(pwm_x, chn, &pwm_pair_config->pwm[0], true);
80008b9c:	4712                	lw	a4,4(sp)
80008b9e:	00b14783          	lbu	a5,11(sp)
80008ba2:	4685                	li	a3,1
80008ba4:	863a                	mv	a2,a4
80008ba6:	85be                	mv	a1,a5
80008ba8:	4532                	lw	a0,12(sp)
80008baa:	a0bfc0ef          	jal	800055b4 <pwmv2_config_pwm>
    pwmv2_config_pwm(pwm_x, chn + 1, &pwm_pair_config->pwm[1], true);
80008bae:	00b14783          	lbu	a5,11(sp)
80008bb2:	0785                	addi	a5,a5,1
80008bb4:	0ff7f713          	zext.b	a4,a5
80008bb8:	4792                	lw	a5,4(sp)
80008bba:	07f1                	addi	a5,a5,28
80008bbc:	4685                	li	a3,1
80008bbe:	863e                	mv	a2,a5
80008bc0:	85ba                	mv	a1,a4
80008bc2:	4532                	lw	a0,12(sp)
80008bc4:	9f1fc0ef          	jal	800055b4 <pwmv2_config_pwm>

    return status_success;
80008bc8:	4781                	li	a5,0
}
80008bca:	853e                	mv	a0,a5
80008bcc:	50b2                	lw	ra,44(sp)
80008bce:	6145                	addi	sp,sp,48
80008bd0:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_freq_in_hz:

80008bd2 <pllctlv2_get_pll_freq_in_hz>:
        }
    }
}

uint32_t pllctlv2_get_pll_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll)
{
80008bd2:	7139                	addi	sp,sp,-64
80008bd4:	de06                	sw	ra,60(sp)
80008bd6:	c62a                	sw	a0,12(sp)
80008bd8:	87ae                	mv	a5,a1
80008bda:	00f105a3          	sb	a5,11(sp)
    uint32_t freq = 0;
80008bde:	d602                	sw	zero,44(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008be0:	47b2                	lw	a5,12(sp)
80008be2:	12078d63          	beqz	a5,80008d1c <.L34>
80008be6:	00b14703          	lbu	a4,11(sp)
80008bea:	4789                	li	a5,2
80008bec:	12e7e863          	bltu	a5,a4,80008d1c <.L34>

80008bf0 <.LBB3>:
        uint32_t mfi = PLLCTLV2_PLL_MFI_MFI_GET(ptr->PLL[pll].MFI);
80008bf0:	00b14783          	lbu	a5,11(sp)
80008bf4:	4732                	lw	a4,12(sp)
80008bf6:	0785                	addi	a5,a5,1
80008bf8:	079e                	slli	a5,a5,0x7
80008bfa:	97ba                	add	a5,a5,a4
80008bfc:	439c                	lw	a5,0(a5)
80008bfe:	07f7f793          	andi	a5,a5,127
80008c02:	d23e                	sw	a5,36(sp)
        uint32_t mfn = PLLCTLV2_PLL_MFN_MFN_GET(ptr->PLL[pll].MFN);
80008c04:	00b14783          	lbu	a5,11(sp)
80008c08:	4732                	lw	a4,12(sp)
80008c0a:	0785                	addi	a5,a5,1
80008c0c:	079e                	slli	a5,a5,0x7
80008c0e:	97ba                	add	a5,a5,a4
80008c10:	43d8                	lw	a4,4(a5)
80008c12:	400007b7          	lui	a5,0x40000
80008c16:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008c18:	8ff9                	and	a5,a5,a4
80008c1a:	d03e                	sw	a5,32(sp)
        uint32_t mfd = PLLCTLV2_PLL_MFD_MFD_GET(ptr->PLL[pll].MFD);
80008c1c:	00b14783          	lbu	a5,11(sp)
80008c20:	4732                	lw	a4,12(sp)
80008c22:	0785                	addi	a5,a5,1
80008c24:	079e                	slli	a5,a5,0x7
80008c26:	97ba                	add	a5,a5,a4
80008c28:	4798                	lw	a4,8(a5)
80008c2a:	400007b7          	lui	a5,0x40000
80008c2e:	17fd                	addi	a5,a5,-1 # 3fffffff <_extram_size+0x3dffffff>
80008c30:	8ff9                	and	a5,a5,a4
80008c32:	ce3e                	sw	a5,28(sp)
        /* Trade-off for avoiding the float computing.
         * Ensure both `mfd` and `PLLCTLV2_PLL_XTAL_FREQ` are n * `FREQ_1MHz`, n is a positive integer
         */
        assert((mfd / FREQ_1MHz) * FREQ_1MHz == mfd);
80008c34:	4772                	lw	a4,28(sp)
80008c36:	431be7b7          	lui	a5,0x431be
80008c3a:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008c3e:	02f737b3          	mulhu	a5,a4,a5
80008c42:	83c9                	srli	a5,a5,0x12
80008c44:	000f46b7          	lui	a3,0xf4
80008c48:	24068693          	addi	a3,a3,576 # f4240 <__AXI_SRAM_segment_size__+0x74240>
80008c4c:	02d787b3          	mul	a5,a5,a3
80008c50:	40f707b3          	sub	a5,a4,a5
80008c54:	cf89                	beqz	a5,80008c6e <.L35>
80008c56:	06f00613          	li	a2,111
80008c5a:	800047b7          	lui	a5,0x80004
80008c5e:	a4078593          	addi	a1,a5,-1472 # 80003a40 <.LC0>
80008c62:	800047b7          	lui	a5,0x80004
80008c66:	a8078513          	addi	a0,a5,-1408 # 80003a80 <.LC1>
80008c6a:	eb5fc0ef          	jal	80005b1e <__SEGGER_RTL_X_assert>

80008c6e <.L35>:
        assert((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * FREQ_1MHz == PLLCTLV2_PLL_XTAL_FREQ);

        uint32_t scaled_num;
        uint32_t scaled_denom;
        uint32_t shifted_mfn;
        uint32_t max_mfn = 0xFFFFFFFF / (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz);
80008c6e:	0aaab7b7          	lui	a5,0xaaab
80008c72:	aaa78793          	addi	a5,a5,-1366 # aaaaaaa <_extram_size+0x8aaaaaa>
80008c76:	cc3e                	sw	a5,24(sp)
        if (mfn < max_mfn) {
80008c78:	5702                	lw	a4,32(sp)
80008c7a:	47e2                	lw	a5,24(sp)
80008c7c:	02f77f63          	bgeu	a4,a5,80008cba <.L36>
            scaled_num =  (PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * mfn;
80008c80:	5702                	lw	a4,32(sp)
80008c82:	87ba                	mv	a5,a4
80008c84:	0786                	slli	a5,a5,0x1
80008c86:	97ba                	add	a5,a5,a4
80008c88:	078e                	slli	a5,a5,0x3
80008c8a:	c83e                	sw	a5,16(sp)
            scaled_denom = mfd / FREQ_1MHz;
80008c8c:	4772                	lw	a4,28(sp)
80008c8e:	431be7b7          	lui	a5,0x431be
80008c92:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008c96:	02f737b3          	mulhu	a5,a4,a5
80008c9a:	83c9                	srli	a5,a5,0x12
80008c9c:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + scaled_num / scaled_denom;
80008c9e:	5712                	lw	a4,36(sp)
80008ca0:	016e37b7          	lui	a5,0x16e3
80008ca4:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008ca8:	02f70733          	mul	a4,a4,a5
80008cac:	46c2                	lw	a3,16(sp)
80008cae:	47d2                	lw	a5,20(sp)
80008cb0:	02f6d7b3          	divu	a5,a3,a5
80008cb4:	97ba                	add	a5,a5,a4
80008cb6:	d63e                	sw	a5,44(sp)
80008cb8:	a095                	j	80008d1c <.L34>

80008cba <.L36>:
        } else {
            shifted_mfn = mfn;
80008cba:	5782                	lw	a5,32(sp)
80008cbc:	d43e                	sw	a5,40(sp)
            while (shifted_mfn > max_mfn) {
80008cbe:	a021                	j	80008cc6 <.L37>

80008cc0 <.L38>:
                shifted_mfn >>= 1;
80008cc0:	57a2                	lw	a5,40(sp)
80008cc2:	8385                	srli	a5,a5,0x1
80008cc4:	d43e                	sw	a5,40(sp)

80008cc6 <.L37>:
            while (shifted_mfn > max_mfn) {
80008cc6:	5722                	lw	a4,40(sp)
80008cc8:	47e2                	lw	a5,24(sp)
80008cca:	fee7ebe3          	bltu	a5,a4,80008cc0 <.L38>
            }
            scaled_denom = mfd / FREQ_1MHz;
80008cce:	4772                	lw	a4,28(sp)
80008cd0:	431be7b7          	lui	a5,0x431be
80008cd4:	e8378793          	addi	a5,a5,-381 # 431bde83 <_extram_size+0x411bde83>
80008cd8:	02f737b3          	mulhu	a5,a4,a5
80008cdc:	83c9                	srli	a5,a5,0x12
80008cde:	ca3e                	sw	a5,20(sp)
            freq = PLLCTLV2_PLL_XTAL_FREQ * mfi + ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * shifted_mfn) / scaled_denom +  ((PLLCTLV2_PLL_XTAL_FREQ / FREQ_1MHz) * (mfn - shifted_mfn)) / scaled_denom;
80008ce0:	5712                	lw	a4,36(sp)
80008ce2:	016e37b7          	lui	a5,0x16e3
80008ce6:	60078793          	addi	a5,a5,1536 # 16e3600 <__SHARE_RAM_segment_end__+0x3e3600>
80008cea:	02f706b3          	mul	a3,a4,a5
80008cee:	5722                	lw	a4,40(sp)
80008cf0:	87ba                	mv	a5,a4
80008cf2:	0786                	slli	a5,a5,0x1
80008cf4:	97ba                	add	a5,a5,a4
80008cf6:	078e                	slli	a5,a5,0x3
80008cf8:	873e                	mv	a4,a5
80008cfa:	47d2                	lw	a5,20(sp)
80008cfc:	02f757b3          	divu	a5,a4,a5
80008d00:	96be                	add	a3,a3,a5
80008d02:	5702                	lw	a4,32(sp)
80008d04:	57a2                	lw	a5,40(sp)
80008d06:	8f1d                	sub	a4,a4,a5
80008d08:	87ba                	mv	a5,a4
80008d0a:	0786                	slli	a5,a5,0x1
80008d0c:	97ba                	add	a5,a5,a4
80008d0e:	078e                	slli	a5,a5,0x3
80008d10:	873e                	mv	a4,a5
80008d12:	47d2                	lw	a5,20(sp)
80008d14:	02f757b3          	divu	a5,a4,a5
80008d18:	97b6                	add	a5,a5,a3
80008d1a:	d63e                	sw	a5,44(sp)

80008d1c <.L34>:
        }
    }
    return freq;
80008d1c:	57b2                	lw	a5,44(sp)
}
80008d1e:	853e                	mv	a0,a5
80008d20:	50f2                	lw	ra,60(sp)
80008d22:	6121                	addi	sp,sp,64
80008d24:	8082                	ret

Disassembly of section .text.pllctlv2_get_pll_postdiv_freq_in_hz:

80008d26 <pllctlv2_get_pll_postdiv_freq_in_hz>:

uint32_t pllctlv2_get_pll_postdiv_freq_in_hz(PLLCTLV2_Type *ptr, pllctlv2_pll_t pll, pllctlv2_clk_t clk)
{
80008d26:	7179                	addi	sp,sp,-48
80008d28:	d606                	sw	ra,44(sp)
80008d2a:	c62a                	sw	a0,12(sp)
80008d2c:	87ae                	mv	a5,a1
80008d2e:	8732                	mv	a4,a2
80008d30:	00f105a3          	sb	a5,11(sp)
80008d34:	87ba                	mv	a5,a4
80008d36:	00f10523          	sb	a5,10(sp)
    uint32_t postdiv_freq = 0;
80008d3a:	ce02                	sw	zero,28(sp)
    if ((ptr != NULL) && (pll < PLLCTL_SOC_PLL_MAX_COUNT)) {
80008d3c:	47b2                	lw	a5,12(sp)
80008d3e:	cba5                	beqz	a5,80008dae <.L41>
80008d40:	00b14703          	lbu	a4,11(sp)
80008d44:	4789                	li	a5,2
80008d46:	06e7e463          	bltu	a5,a4,80008dae <.L41>

80008d4a <.LBB4>:
        uint32_t postdiv = PLLCTLV2_PLL_DIV_DIV_GET(ptr->PLL[pll].DIV[clk]);
80008d4a:	00b14683          	lbu	a3,11(sp)
80008d4e:	00a14783          	lbu	a5,10(sp)
80008d52:	4732                	lw	a4,12(sp)
80008d54:	0696                	slli	a3,a3,0x5
80008d56:	97b6                	add	a5,a5,a3
80008d58:	03078793          	addi	a5,a5,48
80008d5c:	078a                	slli	a5,a5,0x2
80008d5e:	97ba                	add	a5,a5,a4
80008d60:	439c                	lw	a5,0(a5)
80008d62:	03f7f793          	andi	a5,a5,63
80008d66:	cc3e                	sw	a5,24(sp)
        uint32_t pll_freq = pllctlv2_get_pll_freq_in_hz(ptr, pll);
80008d68:	00b14783          	lbu	a5,11(sp)
80008d6c:	85be                	mv	a1,a5
80008d6e:	4532                	lw	a0,12(sp)
80008d70:	358d                	jal	80008bd2 <pllctlv2_get_pll_freq_in_hz>
80008d72:	ca2a                	sw	a0,20(sp)
        postdiv_freq = (uint32_t) (pll_freq / (100 + postdiv * 100 / 5U) * 100);
80008d74:	4762                	lw	a4,24(sp)
80008d76:	87ba                	mv	a5,a4
80008d78:	078a                	slli	a5,a5,0x2
80008d7a:	97ba                	add	a5,a5,a4
80008d7c:	00279713          	slli	a4,a5,0x2
80008d80:	97ba                	add	a5,a5,a4
80008d82:	078a                	slli	a5,a5,0x2
80008d84:	873e                	mv	a4,a5
80008d86:	ccccd7b7          	lui	a5,0xccccd
80008d8a:	ccd78793          	addi	a5,a5,-819 # cccccccd <__FLASH_segment_end__+0x4bcccccd>
80008d8e:	02f737b3          	mulhu	a5,a4,a5
80008d92:	8389                	srli	a5,a5,0x2
80008d94:	06478793          	addi	a5,a5,100
80008d98:	4752                	lw	a4,20(sp)
80008d9a:	02f75733          	divu	a4,a4,a5
80008d9e:	87ba                	mv	a5,a4
80008da0:	078a                	slli	a5,a5,0x2
80008da2:	97ba                	add	a5,a5,a4
80008da4:	00279713          	slli	a4,a5,0x2
80008da8:	97ba                	add	a5,a5,a4
80008daa:	078a                	slli	a5,a5,0x2
80008dac:	ce3e                	sw	a5,28(sp)

80008dae <.L41>:
    }

    return postdiv_freq;
80008dae:	47f2                	lw	a5,28(sp)
}
80008db0:	853e                	mv	a0,a5
80008db2:	50b2                	lw	ra,44(sp)
80008db4:	6145                	addi	sp,sp,48
80008db6:	8082                	ret

Disassembly of section .text.adc16_get_channel_default_config:

80008db8 <adc16_get_channel_default_config>:

void adc16_get_channel_default_config(adc16_channel_config_t *config)
{
80008db8:	1141                	addi	sp,sp,-16
80008dba:	c62a                	sw	a0,12(sp)
    config->ch                 = 0;
80008dbc:	47b2                	lw	a5,12(sp)
80008dbe:	00078023          	sb	zero,0(a5)
    config->sample_cycle       = 10;
80008dc2:	47b2                	lw	a5,12(sp)
80008dc4:	4729                	li	a4,10
80008dc6:	c798                	sw	a4,8(a5)
    config->sample_cycle_shift = 0;
80008dc8:	47b2                	lw	a5,12(sp)
80008dca:	000783a3          	sb	zero,7(a5)
    config->thshdh             = 0xffff;
80008dce:	47b2                	lw	a5,12(sp)
80008dd0:	577d                	li	a4,-1
80008dd2:	00e79123          	sh	a4,2(a5)
    config->thshdl             = 0x0000;
80008dd6:	47b2                	lw	a5,12(sp)
80008dd8:	00079223          	sh	zero,4(a5)
    config->wdog_int_en        = false;
80008ddc:	47b2                	lw	a5,12(sp)
80008dde:	00078323          	sb	zero,6(a5)
}
80008de2:	0001                	nop
80008de4:	0141                	addi	sp,sp,16
80008de6:	8082                	ret

Disassembly of section .text.adc16_do_calibration:

80008de8 <adc16_do_calibration>:

static hpm_stat_t adc16_do_calibration(ADC16_Type *ptr)
{
80008de8:	7155                	addi	sp,sp,-208
80008dea:	c786                	sw	ra,204(sp)
80008dec:	c62a                	sw	a0,12(sp)
    uint64_t param64;
    uint32_t param32;
    uint32_t temp;

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
80008dee:	4532                	lw	a0,12(sp)
80008df0:	6585                	lui	a1,0x1
80008df2:	95aa                	add	a1,a1,a0
80008df4:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008df8:	89bd                	andi	a1,a1,15
80008dfa:	db2e                	sw	a1,180(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008dfc:	4532                	lw	a0,12(sp)
80008dfe:	6585                	lui	a1,0x1
80008e00:	95aa                	add	a1,a1,a0
80008e02:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008e06:	99c1                	andi	a1,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80008e08:	0015e513          	ori	a0,a1,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008e0c:	4332                	lw	t1,12(sp)
80008e0e:	6585                	lui	a1,0x1
80008e10:	959a                	add	a1,a1,t1
80008e12:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008e16:	4532                	lw	a0,12(sp)
80008e18:	6585                	lui	a1,0x1
80008e1a:	95aa                	add	a1,a1,a0
80008e1c:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008e20:	6585                	lui	a1,0x1
80008e22:	8d4d                	or	a0,a0,a1
80008e24:	4332                	lw	t1,12(sp)
80008e26:	6585                	lui	a1,0x1
80008e28:	959a                	add	a1,a1,t1
80008e2a:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008e2e:	df02                	sw	zero,188(sp)
80008e30:	a811                	j	80008e44 <.L4>

80008e32 <.L5>:
        adc16_params[i] = 0;
80008e32:	557a                	lw	a0,188(sp)
80008e34:	080c                	addi	a1,sp,16
80008e36:	050a                	slli	a0,a0,0x2
80008e38:	95aa                	add	a1,a1,a0
80008e3a:	0005a023          	sw	zero,0(a1)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008e3e:	55fa                	lw	a1,188(sp)
80008e40:	0585                	addi	a1,a1,1
80008e42:	df2e                	sw	a1,188(sp)

80008e44 <.L4>:
80008e44:	557a                	lw	a0,188(sp)
80008e46:	02100593          	li	a1,33
80008e4a:	fea5f4e3          	bgeu	a1,a0,80008e32 <.L5>
    }

    /* Enable reg_en */
    /* Enable bandgap_en */
    ptr->ADC16_CONFIG0 |= ADC16_ADC16_CONFIG0_REG_EN_MASK
80008e4e:	4532                	lw	a0,12(sp)
80008e50:	6585                	lui	a1,0x1
80008e52:	95aa                	add	a1,a1,a0
80008e54:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008e58:	018005b7          	lui	a1,0x1800
80008e5c:	8d4d                	or	a0,a0,a1
80008e5e:	4332                	lw	t1,12(sp)
80008e60:	6585                	lui	a1,0x1
80008e62:	959a                	add	a1,a1,t1
80008e64:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
                       |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK;

    /* Set cal_avg_cfg for 32 loops */
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
80008e68:	4532                	lw	a0,12(sp)
80008e6a:	6585                	lui	a1,0x1
80008e6c:	95aa                	add	a1,a1,a0
80008e6e:	4445a503          	lw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
80008e72:	ff9005b7          	lui	a1,0xff900
80008e76:	15fd                	addi	a1,a1,-1 # ff8fffff <__AHB_SRAM_segment_end__+0xf6f7fff>
80008e78:	8d6d                	and	a0,a0,a1
                       | ADC16_ADC16_CONFIG0_CAL_AVG_CFG_SET(5);
80008e7a:	005005b7          	lui	a1,0x500
80008e7e:	8d4d                	or	a0,a0,a1
    ptr->ADC16_CONFIG0 = (ptr->ADC16_CONFIG0 & ~ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK)
80008e80:	4332                	lw	t1,12(sp)
80008e82:	6585                	lui	a1,0x1
80008e84:	959a                	add	a1,a1,t1
80008e86:	44a5a223          	sw	a0,1092(a1) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Enable ahb_en */
    ptr->ADC_CFG0 |= ADC16_ADC_CFG0_ADC_AHB_EN_MASK | (1 << 2);
80008e8a:	4532                	lw	a0,12(sp)
80008e8c:	6585                	lui	a1,0x1
80008e8e:	95aa                	add	a1,a1,a0
80008e90:	1085a503          	lw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>
80008e94:	200005b7          	lui	a1,0x20000
80008e98:	0591                	addi	a1,a1,4 # 20000004 <_extram_size+0x1e000004>
80008e9a:	8d4d                	or	a0,a0,a1
80008e9c:	4332                	lw	t1,12(sp)
80008e9e:	6585                	lui	a1,0x1
80008ea0:	959a                	add	a1,a1,t1
80008ea2:	10a5a423          	sw	a0,264(a1) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80008ea6:	4532                	lw	a0,12(sp)
80008ea8:	6585                	lui	a1,0x1
80008eaa:	95aa                	add	a1,a1,a0
80008eac:	2005a503          	lw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008eb0:	75fd                	lui	a1,0xfffff
80008eb2:	15fd                	addi	a1,a1,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
80008eb4:	8d6d                	and	a0,a0,a1
80008eb6:	4332                	lw	t1,12(sp)
80008eb8:	6585                	lui	a1,0x1
80008eba:	959a                	add	a1,a1,t1
80008ebc:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008ec0:	4532                	lw	a0,12(sp)
80008ec2:	6585                	lui	a1,0x1
80008ec4:	95aa                	add	a1,a1,a0
80008ec6:	1045a583          	lw	a1,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80008eca:	ff05f513          	andi	a0,a1,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80008ece:	55da                	lw	a1,180(sp)
80008ed0:	89bd                	andi	a1,a1,15
80008ed2:	8d4d                	or	a0,a0,a1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80008ed4:	4332                	lw	t1,12(sp)
80008ed6:	6585                	lui	a1,0x1
80008ed8:	959a                	add	a1,a1,t1
80008eda:	10a5a223          	sw	a0,260(a1) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    for (j = 0; j < 4; j++) {
80008ede:	dd02                	sw	zero,184(sp)
80008ee0:	a841                	j	80008f70 <.L6>

80008ee2 <.L10>:
        /* Set startcal */
        ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_STARTCAL_MASK;
80008ee2:	4532                	lw	a0,12(sp)
80008ee4:	6585                	lui	a1,0x1
80008ee6:	95aa                	add	a1,a1,a0
80008ee8:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008eec:	0045e513          	ori	a0,a1,4
80008ef0:	4332                	lw	t1,12(sp)
80008ef2:	6585                	lui	a1,0x1
80008ef4:	959a                	add	a1,a1,t1
80008ef6:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Clear startcal */
        ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_STARTCAL_MASK;
80008efa:	4532                	lw	a0,12(sp)
80008efc:	6585                	lui	a1,0x1
80008efe:	95aa                	add	a1,a1,a0
80008f00:	2005a583          	lw	a1,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80008f04:	ffb5f513          	andi	a0,a1,-5
80008f08:	4332                	lw	t1,12(sp)
80008f0a:	6585                	lui	a1,0x1
80008f0c:	959a                	add	a1,a1,t1
80008f0e:	20a5a023          	sw	a0,512(a1) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

        /* Polling calibration status */
        while (ADC16_ANA_STATUS_CALON_GET(ptr->ANA_STATUS)) {
80008f12:	0001                	nop

80008f14 <.L7>:
80008f14:	4532                	lw	a0,12(sp)
80008f16:	6585                	lui	a1,0x1
80008f18:	95aa                	add	a1,a1,a0
80008f1a:	2105a583          	lw	a1,528(a1) # 1210 <__NOR_CFG_OPTION_segment_size__+0x610>
80008f1e:	0805f593          	andi	a1,a1,128
80008f22:	f9ed                	bnez	a1,80008f14 <.L7>
        }

        /* Read parameters */
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008f24:	df02                	sw	zero,188(sp)
80008f26:	a82d                	j	80008f60 <.L8>

80008f28 <.L9>:
            adc16_params[i] += ADC16_ADC16_PARAMS_PARAM_VAL_GET(ptr->ADC16_PARAMS[i]);
80008f28:	4532                	lw	a0,12(sp)
80008f2a:	537a                	lw	t1,188(sp)
80008f2c:	6585                	lui	a1,0x1
80008f2e:	a0058593          	addi	a1,a1,-1536 # a00 <__ILM_segment_used_end__+0x112>
80008f32:	959a                	add	a1,a1,t1
80008f34:	0586                	slli	a1,a1,0x1
80008f36:	95aa                	add	a1,a1,a0
80008f38:	0005d583          	lhu	a1,0(a1)
80008f3c:	0805c5b3          	zext.h	a1,a1
80008f40:	832e                	mv	t1,a1
80008f42:	557a                	lw	a0,188(sp)
80008f44:	080c                	addi	a1,sp,16
80008f46:	050a                	slli	a0,a0,0x2
80008f48:	95aa                	add	a1,a1,a0
80008f4a:	418c                	lw	a1,0(a1)
80008f4c:	00b30533          	add	a0,t1,a1
80008f50:	537a                	lw	t1,188(sp)
80008f52:	080c                	addi	a1,sp,16
80008f54:	030a                	slli	t1,t1,0x2
80008f56:	959a                	add	a1,a1,t1
80008f58:	c188                	sw	a0,0(a1)
        for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80008f5a:	55fa                	lw	a1,188(sp)
80008f5c:	0585                	addi	a1,a1,1
80008f5e:	df2e                	sw	a1,188(sp)

80008f60 <.L8>:
80008f60:	557a                	lw	a0,188(sp)
80008f62:	02100593          	li	a1,33
80008f66:	fca5f1e3          	bgeu	a1,a0,80008f28 <.L9>
    for (j = 0; j < 4; j++) {
80008f6a:	55ea                	lw	a1,184(sp)
80008f6c:	0585                	addi	a1,a1,1
80008f6e:	dd2e                	sw	a1,184(sp)

80008f70 <.L6>:
80008f70:	556a                	lw	a0,184(sp)
80008f72:	458d                	li	a1,3
80008f74:	f6a5f7e3          	bgeu	a1,a0,80008ee2 <.L10>
        }
    }

    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] -= 0x800;
80008f78:	45da                	lw	a1,148(sp)
80008f7a:	80058593          	addi	a1,a1,-2048
80008f7e:	cb2e                	sw	a1,148(sp)
    param01 = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] - adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
80008f80:	454a                	lw	a0,144(sp)
80008f82:	45da                	lw	a1,148(sp)
80008f84:	40b505b3          	sub	a1,a0,a1
80008f88:	d92e                	sw	a1,176(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
80008f8a:	4542                	lw	a0,16(sp)
                                                    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33];
80008f8c:	45da                	lw	a1,148(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] -
80008f8e:	40b505b3          	sub	a1,a0,a1
80008f92:	c92e                	sw	a1,144(sp)
    adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA00] = 0;
80008f94:	c802                	sw	zero,16(sp)

    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
80008f96:	4585                	li	a1,1
80008f98:	df2e                	sw	a1,188(sp)
80008f9a:	a815                	j	80008fce <.L11>

80008f9c <.L12>:
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80008f9c:	454a                	lw	a0,144(sp)
80008f9e:	537a                	lw	t1,188(sp)
80008fa0:	080c                	addi	a1,sp,16
80008fa2:	030a                	slli	t1,t1,0x2
80008fa4:	959a                	add	a1,a1,t1
80008fa6:	418c                	lw	a1,0(a1)
80008fa8:	952e                	add	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
80008faa:	45da                	lw	a1,148(sp)
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80008fac:	8d0d                	sub	a0,a0,a1
                          adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA33] + adc16_params[i - 1];
80008fae:	55fa                	lw	a1,188(sp)
80008fb0:	fff58313          	addi	t1,a1,-1
80008fb4:	080c                	addi	a1,sp,16
80008fb6:	030a                	slli	t1,t1,0x2
80008fb8:	959a                	add	a1,a1,t1
80008fba:	418c                	lw	a1,0(a1)
80008fbc:	952e                	add	a0,a0,a1
        adc16_params[i] = adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32] + adc16_params[i] -
80008fbe:	537a                	lw	t1,188(sp)
80008fc0:	080c                	addi	a1,sp,16
80008fc2:	030a                	slli	t1,t1,0x2
80008fc4:	959a                	add	a1,a1,t1
80008fc6:	c188                	sw	a0,0(a1)
    for (i = 1; i < ADC16_SOC_PARAMS_LEN - 2; i++) {
80008fc8:	55fa                	lw	a1,188(sp)
80008fca:	0585                	addi	a1,a1,1
80008fcc:	df2e                	sw	a1,188(sp)

80008fce <.L11>:
80008fce:	557a                	lw	a0,188(sp)
80008fd0:	45fd                	li	a1,31
80008fd2:	fca5f5e3          	bgeu	a1,a0,80008f9c <.L12>
    }

    param02 = (param01 + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA31] + adc16_params[ADC16_ADC16_PARAMS_ADC16_PARA32]) >> 6;
80008fd6:	453a                	lw	a0,140(sp)
80008fd8:	55ca                	lw	a1,176(sp)
80008fda:	952e                	add	a0,a0,a1
80008fdc:	45ca                	lw	a1,144(sp)
80008fde:	95aa                	add	a1,a1,a0
80008fe0:	8199                	srli	a1,a1,0x6
80008fe2:	d72e                	sw	a1,172(sp)
    param64 = 0x10000ll * param02;
80008fe4:	55ba                	lw	a1,172(sp)
80008fe6:	862e                	mv	a2,a1
80008fe8:	4681                	li	a3,0
80008fea:	01065593          	srli	a1,a2,0x10
80008fee:	01069793          	slli	a5,a3,0x10
80008ff2:	8fcd                	or	a5,a5,a1
80008ff4:	01061713          	slli	a4,a2,0x10
80008ff8:	d13a                	sw	a4,160(sp)
80008ffa:	d33e                	sw	a5,164(sp)
    param64 = param64 / (0x20000 - param02 / 2);
80008ffc:	57ba                	lw	a5,172(sp)
80008ffe:	8385                	srli	a5,a5,0x1
80009000:	00020737          	lui	a4,0x20
80009004:	40f707b3          	sub	a5,a4,a5
80009008:	883e                	mv	a6,a5
8000900a:	4881                	li	a7,0
8000900c:	8642                	mv	a2,a6
8000900e:	86c6                	mv	a3,a7
80009010:	550a                	lw	a0,160(sp)
80009012:	559a                	lw	a1,164(sp)
80009014:	1af000ef          	jal	800099c2 <__udivdi3>
80009018:	872a                	mv	a4,a0
8000901a:	87ae                	mv	a5,a1
8000901c:	d13a                	sw	a4,160(sp)
8000901e:	d33e                	sw	a5,164(sp)
    param32 = (uint32_t)param64;
80009020:	578a                	lw	a5,160(sp)
80009022:	cf3e                	sw	a5,156(sp)

    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80009024:	df02                	sw	zero,188(sp)
80009026:	a005                	j	80009046 <.L13>

80009028 <.L14>:
        adc16_params[i] >>= 6;
80009028:	577a                	lw	a4,188(sp)
8000902a:	081c                	addi	a5,sp,16
8000902c:	070a                	slli	a4,a4,0x2
8000902e:	97ba                	add	a5,a5,a4
80009030:	439c                	lw	a5,0(a5)
80009032:	0067d713          	srli	a4,a5,0x6
80009036:	56fa                	lw	a3,188(sp)
80009038:	081c                	addi	a5,sp,16
8000903a:	068a                	slli	a3,a3,0x2
8000903c:	97b6                	add	a5,a5,a3
8000903e:	c398                	sw	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN; i++) {
80009040:	57fa                	lw	a5,188(sp)
80009042:	0785                	addi	a5,a5,1
80009044:	df3e                	sw	a5,188(sp)

80009046 <.L13>:
80009046:	577a                	lw	a4,188(sp)
80009048:	02100793          	li	a5,33
8000904c:	fce7fee3          	bgeu	a5,a4,80009028 <.L14>
    }

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80009050:	4732                	lw	a4,12(sp)
80009052:	6785                	lui	a5,0x1
80009054:	97ba                	add	a5,a5,a4
80009056:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000905a:	6785                	lui	a5,0x1
8000905c:	8f5d                	or	a4,a4,a5
8000905e:	46b2                	lw	a3,12(sp)
80009060:	6785                	lui	a5,0x1
80009062:	97b6                	add	a5,a5,a3
80009064:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80009068:	4732                	lw	a4,12(sp)
8000906a:	6785                	lui	a5,0x1
8000906c:	97ba                	add	a5,a5,a4
8000906e:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80009072:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
80009074:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80009078:	46b2                	lw	a3,12(sp)
8000907a:	6785                	lui	a5,0x1
8000907c:	97b6                	add	a5,a5,a3
8000907e:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Write parameters */
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
80009082:	df02                	sw	zero,188(sp)
80009084:	a02d                	j	800090ae <.L15>

80009086 <.L16>:
        ptr->ADC16_PARAMS[i] = (uint16_t)(adc16_params[i]);
80009086:	577a                	lw	a4,188(sp)
80009088:	081c                	addi	a5,sp,16
8000908a:	070a                	slli	a4,a4,0x2
8000908c:	97ba                	add	a5,a5,a4
8000908e:	439c                	lw	a5,0(a5)
80009090:	0807c733          	zext.h	a4,a5
80009094:	46b2                	lw	a3,12(sp)
80009096:	567a                	lw	a2,188(sp)
80009098:	6785                	lui	a5,0x1
8000909a:	a0078793          	addi	a5,a5,-1536 # a00 <__ILM_segment_used_end__+0x112>
8000909e:	97b2                	add	a5,a5,a2
800090a0:	0786                	slli	a5,a5,0x1
800090a2:	97b6                	add	a5,a5,a3
800090a4:	00e79023          	sh	a4,0(a5)
    for (i = 0; i < ADC16_SOC_PARAMS_LEN ; i++) {
800090a8:	57fa                	lw	a5,188(sp)
800090aa:	0785                	addi	a5,a5,1
800090ac:	df3e                	sw	a5,188(sp)

800090ae <.L15>:
800090ae:	577a                	lw	a4,188(sp)
800090b0:	02100793          	li	a5,33
800090b4:	fce7f9e3          	bgeu	a5,a4,80009086 <.L16>
    }

    /* Set ADC16 Config0 */
    temp = ptr->ADC16_CONFIG0;
800090b8:	4732                	lw	a4,12(sp)
800090ba:	6785                	lui	a5,0x1
800090bc:	97ba                	add	a5,a5,a4
800090be:	4447a783          	lw	a5,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>
800090c2:	cd3e                	sw	a5,152(sp)

    temp &= ~(ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK | ADC16_ADC16_CONFIG0_CONV_PARAM_MASK);
800090c4:	476a                	lw	a4,152(sp)
800090c6:	ff8fc7b7          	lui	a5,0xff8fc
800090ca:	8ff9                	and	a5,a5,a4
800090cc:	cd3e                	sw	a5,152(sp)

    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
         |  ADC16_ADC16_CONFIG0_BANDGAP_EN_MASK
         |  ADC16_ADC16_CONFIG0_CAL_AVG_CFG_MASK
         |  ADC16_ADC16_CONFIG0_CONV_PARAM_SET(param32);
800090ce:	477a                	lw	a4,156(sp)
800090d0:	6791                	lui	a5,0x4
800090d2:	17fd                	addi	a5,a5,-1 # 3fff <__BOOT_HEADER_segment_size__+0x1fff>
800090d4:	8f7d                	and	a4,a4,a5
    temp |= ADC16_ADC16_CONFIG0_REG_EN_MASK
800090d6:	47ea                	lw	a5,152(sp)
800090d8:	8f5d                	or	a4,a4,a5
800090da:	01f007b7          	lui	a5,0x1f00
800090de:	8fd9                	or	a5,a5,a4
800090e0:	cd3e                	sw	a5,152(sp)

    ptr->ADC16_CONFIG0 = temp;
800090e2:	4732                	lw	a4,12(sp)
800090e4:	6785                	lui	a5,0x1
800090e6:	97ba                	add	a5,a5,a4
800090e8:	476a                	lw	a4,152(sp)
800090ea:	44e7a223          	sw	a4,1092(a5) # 1444 <__NOR_CFG_OPTION_segment_size__+0x844>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800090ee:	4732                	lw	a4,12(sp)
800090f0:	6785                	lui	a5,0x1
800090f2:	97ba                	add	a5,a5,a4
800090f4:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800090f8:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
800090fc:	57da                	lw	a5,180(sp)
800090fe:	8bbd                	andi	a5,a5,15
80009100:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
80009102:	46b2                	lw	a3,12(sp)
80009104:	6785                	lui	a5,0x1
80009106:	97b6                	add	a5,a5,a3
80009108:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
8000910c:	4732                	lw	a4,12(sp)
8000910e:	6785                	lui	a5,0x1
80009110:	97ba                	add	a5,a5,a4
80009112:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
80009116:	77fd                	lui	a5,0xfffff
80009118:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
8000911a:	8f7d                	and	a4,a4,a5
8000911c:	46b2                	lw	a3,12(sp)
8000911e:	6785                	lui	a5,0x1
80009120:	97b6                	add	a5,a5,a3
80009122:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    return status_success;
80009126:	4781                	li	a5,0
}
80009128:	853e                	mv	a0,a5
8000912a:	40be                	lw	ra,204(sp)
8000912c:	6169                	addi	sp,sp,208
8000912e:	8082                	ret

Disassembly of section .text.adc16_init:

80009130 <adc16_init>:

    return status_success;
}

hpm_stat_t adc16_init(ADC16_Type *ptr, adc16_config_t *config)
{
80009130:	7179                	addi	sp,sp,-48
80009132:	d606                	sw	ra,44(sp)
80009134:	c62a                	sw	a0,12(sp)
80009136:	c42e                	sw	a1,8(sp)
    uint32_t clk_div_temp;

    /* Set convert clock number and clock period */
    if (config->adc_clk_div - 1 > ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)  {
80009138:	47a2                	lw	a5,8(sp)
8000913a:	43dc                	lw	a5,4(a5)
8000913c:	fff78713          	addi	a4,a5,-1
80009140:	47bd                	li	a5,15
80009142:	00e7f463          	bgeu	a5,a4,8000914a <.L21>
        return status_invalid_argument;
80009146:	4789                	li	a5,2
80009148:	a21d                	j	8000926e <.L22>

8000914a <.L21>:
    }

    /* Set ADC minimum conversion cycle and ADC clock divider */
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
8000914a:	47a2                	lw	a5,8(sp)
8000914c:	0007c783          	lbu	a5,0(a5)
80009150:	0792                	slli	a5,a5,0x4
80009152:	1f07f713          	andi	a4,a5,496
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(config->adc_clk_div - 1);
80009156:	47a2                	lw	a5,8(sp)
80009158:	43dc                	lw	a5,4(a5)
8000915a:	17fd                	addi	a5,a5,-1
8000915c:	8bbd                	andi	a5,a5,15
8000915e:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = ADC16_CONV_CFG1_CONVERT_CLOCK_NUMBER_SET(config->res)
80009160:	46b2                	lw	a3,12(sp)
80009162:	6785                	lui	a5,0x1
80009164:	97b6                	add	a5,a5,a3
80009166:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Set ahb_en */
    /* Set the duration of the conversion */
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
8000916a:	47a2                	lw	a5,8(sp)
8000916c:	00a7c783          	lbu	a5,10(a5)
80009170:	01f79713          	slli	a4,a5,0x1f
                  | ADC16_ADC_CFG0_ADC_AHB_EN_SET(config->adc_ahb_en)
80009174:	47a2                	lw	a5,8(sp)
80009176:	00b7c783          	lbu	a5,11(a5)
8000917a:	01d79693          	slli	a3,a5,0x1d
8000917e:	200007b7          	lui	a5,0x20000
80009182:	8ff5                	and	a5,a5,a3
80009184:	8fd9                	or	a5,a5,a4
                  | ADC16_ADC_CFG0_PORT3_REALTIME_SET(config->port3_realtime);
80009186:	4722                	lw	a4,8(sp)
80009188:	00874703          	lbu	a4,8(a4) # 20008 <__FLASH_segment_used_size__+0x17fc0>
8000918c:	8f5d                	or	a4,a4,a5
    ptr->ADC_CFG0 = ADC16_ADC_CFG0_SEL_SYNC_AHB_SET(config->sel_sync_ahb)
8000918e:	46b2                	lw	a3,12(sp)
80009190:	6785                	lui	a5,0x1
80009192:	97b6                	add	a5,a5,a3
80009194:	10e7a423          	sw	a4,264(a5) # 1108 <__NOR_CFG_OPTION_segment_size__+0x508>

    /* Set wait_dis */
    ptr->BUF_CFG0 = ADC16_BUF_CFG0_WAIT_DIS_SET(config->wait_dis);
80009198:	47a2                	lw	a5,8(sp)
8000919a:	0097c783          	lbu	a5,9(a5)
8000919e:	873e                	mv	a4,a5
800091a0:	47b2                	lw	a5,12(sp)
800091a2:	50e7a023          	sw	a4,1280(a5)

    /* Get input clock divider */
    clk_div_temp = ADC16_CONV_CFG1_CLOCK_DIVIDER_GET(ptr->CONV_CFG1);
800091a6:	4732                	lw	a4,12(sp)
800091a8:	6785                	lui	a5,0x1
800091aa:	97ba                	add	a5,a5,a4
800091ac:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800091b0:	8bbd                	andi	a5,a5,15
800091b2:	ce3e                	sw	a5,28(sp)

    /* Set input clock divider temporarily */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800091b4:	4732                	lw	a4,12(sp)
800091b6:	6785                	lui	a5,0x1
800091b8:	97ba                	add	a5,a5,a4
800091ba:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
800091be:	9bc1                	andi	a5,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(1);
800091c0:	0017e713          	ori	a4,a5,1
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
800091c4:	46b2                	lw	a3,12(sp)
800091c6:	6785                	lui	a5,0x1
800091c8:	97b6                	add	a5,a5,a3
800091ca:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Enable ADC config clock */
    ptr->ANA_CTRL0 |= ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
800091ce:	4732                	lw	a4,12(sp)
800091d0:	6785                	lui	a5,0x1
800091d2:	97ba                	add	a5,a5,a4
800091d4:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
800091d8:	6785                	lui	a5,0x1
800091da:	8f5d                	or	a4,a4,a5
800091dc:	46b2                	lw	a3,12(sp)
800091de:	6785                	lui	a5,0x1
800091e0:	97b6                	add	a5,a5,a3
800091e2:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Set end count */
    ptr->ADC16_CONFIG1 &= ~ADC16_ADC16_CONFIG1_COV_END_CNT_MASK;
800091e6:	4732                	lw	a4,12(sp)
800091e8:	6785                	lui	a5,0x1
800091ea:	97ba                	add	a5,a5,a4
800091ec:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
800091f0:	77f9                	lui	a5,0xffffe
800091f2:	0ff78793          	addi	a5,a5,255 # ffffe0ff <__AHB_SRAM_segment_end__+0xfdf60ff>
800091f6:	8f7d                	and	a4,a4,a5
800091f8:	46b2                	lw	a3,12(sp)
800091fa:	6785                	lui	a5,0x1
800091fc:	97b6                	add	a5,a5,a3
800091fe:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
    ptr->ADC16_CONFIG1 |= ADC16_ADC16_CONFIG1_COV_END_CNT_SET(ADC16_SOC_MAX_CONV_CLK_NUM - config->res + 1);
80009202:	4732                	lw	a4,12(sp)
80009204:	6785                	lui	a5,0x1
80009206:	97ba                	add	a5,a5,a4
80009208:	4607a703          	lw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>
8000920c:	47a2                	lw	a5,8(sp)
8000920e:	0007c783          	lbu	a5,0(a5)
80009212:	86be                	mv	a3,a5
80009214:	47d9                	li	a5,22
80009216:	8f95                	sub	a5,a5,a3
80009218:	00879693          	slli	a3,a5,0x8
8000921c:	6789                	lui	a5,0x2
8000921e:	f0078793          	addi	a5,a5,-256 # 1f00 <__NOR_CFG_OPTION_segment_size__+0x1300>
80009222:	8ff5                	and	a5,a5,a3
80009224:	8f5d                	or	a4,a4,a5
80009226:	46b2                	lw	a3,12(sp)
80009228:	6785                	lui	a5,0x1
8000922a:	97b6                	add	a5,a5,a3
8000922c:	46e7a023          	sw	a4,1120(a5) # 1460 <__NOR_CFG_OPTION_segment_size__+0x860>

    /* Disable ADC config clock */
    ptr->ANA_CTRL0 &= ~ADC16_ANA_CTRL0_ADC_CLK_ON_MASK;
80009230:	4732                	lw	a4,12(sp)
80009232:	6785                	lui	a5,0x1
80009234:	97ba                	add	a5,a5,a4
80009236:	2007a703          	lw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>
8000923a:	77fd                	lui	a5,0xfffff
8000923c:	17fd                	addi	a5,a5,-1 # ffffefff <__AHB_SRAM_segment_end__+0xfdf6fff>
8000923e:	8f7d                	and	a4,a4,a5
80009240:	46b2                	lw	a3,12(sp)
80009242:	6785                	lui	a5,0x1
80009244:	97b6                	add	a5,a5,a3
80009246:	20e7a023          	sw	a4,512(a5) # 1200 <__NOR_CFG_OPTION_segment_size__+0x600>

    /* Recover input clock divider */
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000924a:	4732                	lw	a4,12(sp)
8000924c:	6785                	lui	a5,0x1
8000924e:	97ba                	add	a5,a5,a4
80009250:	1047a783          	lw	a5,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>
80009254:	ff07f713          	andi	a4,a5,-16
                   | ADC16_CONV_CFG1_CLOCK_DIVIDER_SET(clk_div_temp);
80009258:	47f2                	lw	a5,28(sp)
8000925a:	8bbd                	andi	a5,a5,15
8000925c:	8f5d                	or	a4,a4,a5
    ptr->CONV_CFG1 = (ptr->CONV_CFG1 & ~ADC16_CONV_CFG1_CLOCK_DIVIDER_MASK)
8000925e:	46b2                	lw	a3,12(sp)
80009260:	6785                	lui	a5,0x1
80009262:	97b6                	add	a5,a5,a3
80009264:	10e7a223          	sw	a4,260(a5) # 1104 <__NOR_CFG_OPTION_segment_size__+0x504>

    /* Do a calibration */
    adc16_do_calibration(ptr);
80009268:	4532                	lw	a0,12(sp)
8000926a:	3ebd                	jal	80008de8 <adc16_do_calibration>

    return status_success;
8000926c:	4781                	li	a5,0

8000926e <.L22>:
}
8000926e:	853e                	mv	a0,a5
80009270:	50b2                	lw	ra,44(sp)
80009272:	6145                	addi	sp,sp,48
80009274:	8082                	ret

Disassembly of section .text.adc16_init_channel:

80009276 <adc16_init_channel>:

hpm_stat_t adc16_init_channel(ADC16_Type *ptr, adc16_channel_config_t *config)
{
80009276:	1141                	addi	sp,sp,-16
80009278:	c62a                	sw	a0,12(sp)
8000927a:	c42e                	sw	a1,8(sp)
    /* Check the specified channel number */
    if (ADC16_IS_CHANNEL_INVALID(config->ch)) {
8000927c:	47a2                	lw	a5,8(sp)
8000927e:	0007c703          	lbu	a4,0(a5)
80009282:	47bd                	li	a5,15
80009284:	00e7f463          	bgeu	a5,a4,8000928c <.L24>
        return status_invalid_argument;
80009288:	4789                	li	a5,2
8000928a:	a849                	j	8000931c <.L25>

8000928c <.L24>:
    }

    /* Check sample cycle */
    if (ADC16_IS_CHANNEL_SAMPLE_CYCLE_INVALID(config->sample_cycle)) {
8000928c:	47a2                	lw	a5,8(sp)
8000928e:	479c                	lw	a5,8(a5)
80009290:	e399                	bnez	a5,80009296 <.L26>
        return status_invalid_argument;
80009292:	4789                	li	a5,2
80009294:	a061                	j	8000931c <.L25>

80009296 <.L26>:
    }

    /* Set warning threshold */
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
80009296:	47a2                	lw	a5,8(sp)
80009298:	0027d783          	lhu	a5,2(a5)
8000929c:	07c2                	slli	a5,a5,0x10
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
8000929e:	4722                	lw	a4,8(sp)
800092a0:	00475703          	lhu	a4,4(a4)
800092a4:	86ba                	mv	a3,a4
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
800092a6:	4722                	lw	a4,8(sp)
800092a8:	00074703          	lbu	a4,0(a4)
800092ac:	863a                	mv	a2,a4
                                           | ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDL_SET(config->thshdl);
800092ae:	00d7e733          	or	a4,a5,a3
    ptr->PRD_CFG[config->ch].PRD_THSHD_CFG = ADC16_PRD_CFG_PRD_THSHD_CFG_THSHDH_SET(config->thshdh)
800092b2:	46b2                	lw	a3,12(sp)
800092b4:	0c060793          	addi	a5,a2,192
800092b8:	0792                	slli	a5,a5,0x4
800092ba:	97b6                	add	a5,a5,a3
800092bc:	c3d8                	sw	a4,4(a5)

    /* Set ADC sample cycles multiple */
    /* Set ADC sample cycles */
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
800092be:	47a2                	lw	a5,8(sp)
800092c0:	0077c783          	lbu	a5,7(a5)
800092c4:	00979713          	slli	a4,a5,0x9
800092c8:	6785                	lui	a5,0x1
800092ca:	e0078793          	addi	a5,a5,-512 # e00 <__NOR_CFG_OPTION_segment_size__+0x200>
800092ce:	8f7d                	and	a4,a4,a5
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
800092d0:	47a2                	lw	a5,8(sp)
800092d2:	479c                	lw	a5,8(a5)
800092d4:	1ff7f793          	andi	a5,a5,511
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
800092d8:	46a2                	lw	a3,8(sp)
800092da:	0006c683          	lbu	a3,0(a3)
800092de:	8636                	mv	a2,a3
                                | ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SET(config->sample_cycle);
800092e0:	8f5d                	or	a4,a4,a5
    ptr->SAMPLE_CFG[config->ch] = ADC16_SAMPLE_CFG_SAMPLE_CLOCK_NUMBER_SHIFT_SET(config->sample_cycle_shift)
800092e2:	46b2                	lw	a3,12(sp)
800092e4:	40060793          	addi	a5,a2,1024
800092e8:	078a                	slli	a5,a5,0x2
800092ea:	97b6                	add	a5,a5,a3
800092ec:	c398                	sw	a4,0(a5)

    /* Enable watchdog interrupt */
    if (config->wdog_int_en) {
800092ee:	47a2                	lw	a5,8(sp)
800092f0:	0067c783          	lbu	a5,6(a5)
800092f4:	c39d                	beqz	a5,8000931a <.L27>
        ptr->INT_EN |= 1 << config->ch;
800092f6:	4732                	lw	a4,12(sp)
800092f8:	6785                	lui	a5,0x1
800092fa:	97ba                	add	a5,a5,a4
800092fc:	1147a783          	lw	a5,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>
80009300:	4722                	lw	a4,8(sp)
80009302:	00074703          	lbu	a4,0(a4)
80009306:	86ba                	mv	a3,a4
80009308:	4705                	li	a4,1
8000930a:	00d71733          	sll	a4,a4,a3
8000930e:	8f5d                	or	a4,a4,a5
80009310:	46b2                	lw	a3,12(sp)
80009312:	6785                	lui	a5,0x1
80009314:	97b6                	add	a5,a5,a3
80009316:	10e7aa23          	sw	a4,276(a5) # 1114 <__NOR_CFG_OPTION_segment_size__+0x514>

8000931a <.L27>:
    }

    return status_success;
8000931a:	4781                	li	a5,0

8000931c <.L25>:
}
8000931c:	853e                	mv	a0,a5
8000931e:	0141                	addi	sp,sp,16
80009320:	8082                	ret

Disassembly of section .text.adc16_set_pmt_config:

80009322 <adc16_set_pmt_config>:

    return status_success;
}

hpm_stat_t adc16_set_pmt_config(ADC16_Type *ptr, adc16_pmt_config_t *config)
{
80009322:	1101                	addi	sp,sp,-32
80009324:	c62a                	sw	a0,12(sp)
80009326:	c42e                	sw	a1,8(sp)
    uint32_t temp = 0;
80009328:	ce02                	sw	zero,28(sp)

    /* Check the specified trigger length */
    if (ADC16_IS_TRIG_LEN_INVLAID(config->trig_len)) {
8000932a:	47a2                	lw	a5,8(sp)
8000932c:	0097c703          	lbu	a4,9(a5)
80009330:	4791                	li	a5,4
80009332:	00e7f463          	bgeu	a5,a4,8000933a <.L60>
        return status_invalid_argument;
80009336:	4789                	li	a5,2
80009338:	a851                	j	800093cc <.L61>

8000933a <.L60>:
    }

    /* Check the trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(config->trig_ch)) {
8000933a:	47a2                	lw	a5,8(sp)
8000933c:	0087c703          	lbu	a4,8(a5)
80009340:	47ad                	li	a5,11
80009342:	00e7f463          	bgeu	a5,a4,8000934a <.L62>
        return status_invalid_argument;
80009346:	4789                	li	a5,2
80009348:	a051                	j	800093cc <.L61>

8000934a <.L62>:
    }

    temp |= ADC16_CONFIG_TRIG_LEN_SET(config->trig_len - 1);
8000934a:	47a2                	lw	a5,8(sp)
8000934c:	0097c783          	lbu	a5,9(a5)
80009350:	17fd                	addi	a5,a5,-1
80009352:	07fa                	slli	a5,a5,0x1e
80009354:	4772                	lw	a4,28(sp)
80009356:	8fd9                	or	a5,a5,a4
80009358:	ce3e                	sw	a5,28(sp)

8000935a <.LBB3>:

    for (int i = 0; i < config->trig_len; i++) {
8000935a:	cc02                	sw	zero,24(sp)
8000935c:	a881                	j	800093ac <.L63>

8000935e <.L65>:
        if (ADC16_IS_CHANNEL_INVALID(config->adc_ch[i])) {
8000935e:	4722                	lw	a4,8(sp)
80009360:	47e2                	lw	a5,24(sp)
80009362:	97ba                	add	a5,a5,a4
80009364:	0047c703          	lbu	a4,4(a5)
80009368:	47bd                	li	a5,15
8000936a:	00e7f463          	bgeu	a5,a4,80009372 <.L64>
            return status_invalid_argument;
8000936e:	4789                	li	a5,2
80009370:	a8b1                	j	800093cc <.L61>

80009372 <.L64>:
        }

        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
80009372:	4722                	lw	a4,8(sp)
80009374:	47e2                	lw	a5,24(sp)
80009376:	97ba                	add	a5,a5,a4
80009378:	0007c783          	lbu	a5,0(a5)
8000937c:	873e                	mv	a4,a5
8000937e:	47e2                	lw	a5,24(sp)
80009380:	078e                	slli	a5,a5,0x3
80009382:	0795                	addi	a5,a5,5
80009384:	00f71733          	sll	a4,a4,a5
             |  config->adc_ch[i] << (ADC16_CONFIG_CHAN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE);
80009388:	46a2                	lw	a3,8(sp)
8000938a:	47e2                	lw	a5,24(sp)
8000938c:	97b6                	add	a5,a5,a3
8000938e:	0047c783          	lbu	a5,4(a5)
80009392:	86be                	mv	a3,a5
80009394:	47e2                	lw	a5,24(sp)
80009396:	078e                	slli	a5,a5,0x3
80009398:	00f697b3          	sll	a5,a3,a5
8000939c:	8fd9                	or	a5,a5,a4
8000939e:	873e                	mv	a4,a5
        temp |= config->inten[i] << (ADC16_CONFIG_INTEN0_SHIFT + i * ADC_SOC_CONFIG_INTEN_CHAN_BIT_SIZE)
800093a0:	47f2                	lw	a5,28(sp)
800093a2:	8fd9                	or	a5,a5,a4
800093a4:	ce3e                	sw	a5,28(sp)
    for (int i = 0; i < config->trig_len; i++) {
800093a6:	47e2                	lw	a5,24(sp)
800093a8:	0785                	addi	a5,a5,1
800093aa:	cc3e                	sw	a5,24(sp)

800093ac <.L63>:
800093ac:	47a2                	lw	a5,8(sp)
800093ae:	0097c783          	lbu	a5,9(a5)
800093b2:	873e                	mv	a4,a5
800093b4:	47e2                	lw	a5,24(sp)
800093b6:	fae7c4e3          	blt	a5,a4,8000935e <.L65>

800093ba <.LBE3>:
    }

    ptr->CONFIG[config->trig_ch] = temp;
800093ba:	47a2                	lw	a5,8(sp)
800093bc:	0087c783          	lbu	a5,8(a5)
800093c0:	4732                	lw	a4,12(sp)
800093c2:	078a                	slli	a5,a5,0x2
800093c4:	97ba                	add	a5,a5,a4
800093c6:	4772                	lw	a4,28(sp)
800093c8:	c398                	sw	a4,0(a5)

    return status_success;
800093ca:	4781                	li	a5,0

800093cc <.L61>:
}
800093cc:	853e                	mv	a0,a5
800093ce:	6105                	addi	sp,sp,32
800093d0:	8082                	ret

Disassembly of section .text.adc16_enable_pmt_queue:

800093d2 <adc16_enable_pmt_queue>:
    return status_success;
#endif
}

hpm_stat_t adc16_enable_pmt_queue(ADC16_Type *ptr, uint8_t trig_ch)
{
800093d2:	1141                	addi	sp,sp,-16
800093d4:	c62a                	sw	a0,12(sp)
800093d6:	87ae                	mv	a5,a1
800093d8:	00f105a3          	sb	a5,11(sp)
    (void) ptr;
    /* Check the specified trigger channel */
    if (ADC16_IS_TRIG_CH_INVLAID(trig_ch)) {
800093dc:	00b14703          	lbu	a4,11(sp)
800093e0:	47ad                	li	a5,11
800093e2:	00e7f463          	bgeu	a5,a4,800093ea <.L70>
        return status_invalid_argument;
800093e6:	4789                	li	a5,2
800093e8:	a005                	j	80009408 <.L71>

800093ea <.L70>:
    }

#if defined(ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT) && ADC_SOC_PREEMPT_ENABLE_CTRL_SUPPORT
    /* Set queue enable control */
    ptr->CONFIG[trig_ch] |= ADC16_CONFIG_QUEUE_EN_MASK;
800093ea:	00b14783          	lbu	a5,11(sp)
800093ee:	4732                	lw	a4,12(sp)
800093f0:	078a                	slli	a5,a5,0x2
800093f2:	97ba                	add	a5,a5,a4
800093f4:	4398                	lw	a4,0(a5)
800093f6:	00b14783          	lbu	a5,11(sp)
800093fa:	04076713          	ori	a4,a4,64
800093fe:	46b2                	lw	a3,12(sp)
80009400:	078a                	slli	a5,a5,0x2
80009402:	97b6                	add	a5,a5,a3
80009404:	c398                	sw	a4,0(a5)
#endif

    return status_success;
80009406:	4781                	li	a5,0

80009408 <.L71>:
}
80009408:	853e                	mv	a0,a5
8000940a:	0141                	addi	sp,sp,16
8000940c:	8082                	ret

Disassembly of section .text.pcfg_dcdc_set_voltage:

8000940e <pcfg_dcdc_set_voltage>:
{
8000940e:	1101                	addi	sp,sp,-32
80009410:	c62a                	sw	a0,12(sp)
80009412:	87ae                	mv	a5,a1
80009414:	00f11523          	sh	a5,10(sp)
    hpm_stat_t stat = status_success;
80009418:	ce02                	sw	zero,28(sp)
    if ((mv < PCFG_SOC_DCDC_MIN_VOLTAGE_IN_MV) || (mv > PCFG_SOC_DCDC_MAX_VOLTAGE_IN_MV)) {
8000941a:	00a15703          	lhu	a4,10(sp)
8000941e:	25700793          	li	a5,599
80009422:	00e7f863          	bgeu	a5,a4,80009432 <.L26>
80009426:	00a15703          	lhu	a4,10(sp)
8000942a:	55f00793          	li	a5,1375
8000942e:	00e7f463          	bgeu	a5,a4,80009436 <.L27>

80009432 <.L26>:
        return status_invalid_argument;
80009432:	4789                	li	a5,2
80009434:	a831                	j	80009450 <.L28>

80009436 <.L27>:
    ptr->DCDC_MODE = (ptr->DCDC_MODE & ~PCFG_DCDC_MODE_VOLT_MASK) | PCFG_DCDC_MODE_VOLT_SET(mv);
80009436:	47b2                	lw	a5,12(sp)
80009438:	4b98                	lw	a4,16(a5)
8000943a:	77fd                	lui	a5,0xfffff
8000943c:	8f7d                	and	a4,a4,a5
8000943e:	00a15683          	lhu	a3,10(sp)
80009442:	6785                	lui	a5,0x1
80009444:	17fd                	addi	a5,a5,-1 # fff <__NOR_CFG_OPTION_segment_size__+0x3ff>
80009446:	8ff5                	and	a5,a5,a3
80009448:	8f5d                	or	a4,a4,a5
8000944a:	47b2                	lw	a5,12(sp)
8000944c:	cb98                	sw	a4,16(a5)
    return stat;
8000944e:	47f2                	lw	a5,28(sp)

80009450 <.L28>:
}
80009450:	853e                	mv	a0,a5
80009452:	6105                	addi	sp,sp,32
80009454:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_counter_mode:

80009456 <qeiv2_config_z_phase_counter_mode>:
{
80009456:	1141                	addi	sp,sp,-16
80009458:	c62a                	sw	a0,12(sp)
8000945a:	87ae                	mv	a5,a1
8000945c:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ZCNTCFG_MASK) | QEIV2_CR_ZCNTCFG_SET(mode);
80009460:	47b2                	lw	a5,12(sp)
80009462:	4398                	lw	a4,0(a5)
80009464:	ffc007b7          	lui	a5,0xffc00
80009468:	17fd                	addi	a5,a5,-1 # ffbfffff <__AHB_SRAM_segment_end__+0xf9f7fff>
8000946a:	8f7d                	and	a4,a4,a5
8000946c:	00b14783          	lbu	a5,11(sp)
80009470:	01679693          	slli	a3,a5,0x16
80009474:	004007b7          	lui	a5,0x400
80009478:	8ff5                	and	a5,a5,a3
8000947a:	8f5d                	or	a4,a4,a5
8000947c:	47b2                	lw	a5,12(sp)
8000947e:	c398                	sw	a4,0(a5)
}
80009480:	0001                	nop
80009482:	0141                	addi	sp,sp,16
80009484:	8082                	ret

Disassembly of section .text.qeiv2_config_z_phase_calibration:

80009486 <qeiv2_config_z_phase_calibration>:
{
80009486:	1101                	addi	sp,sp,-32
80009488:	c62a                	sw	a0,12(sp)
8000948a:	c42e                	sw	a1,8(sp)
8000948c:	87b2                	mv	a5,a2
8000948e:	8736                	mv	a4,a3
80009490:	00f103a3          	sb	a5,7(sp)
80009494:	87ba                	mv	a5,a4
80009496:	00f10323          	sb	a5,6(sp)
    uint32_t tmp = qeiv2_x->CR;
8000949a:	47b2                	lw	a5,12(sp)
8000949c:	439c                	lw	a5,0(a5)
8000949e:	ce3e                	sw	a5,28(sp)
    qeiv2_x->PHIDX = QEIV2_PHIDX_PHIDX_SET(phidx);
800094a0:	47b2                	lw	a5,12(sp)
800094a2:	4722                	lw	a4,8(sp)
800094a4:	c7d8                	sw	a4,12(a5)
    if (enable) {
800094a6:	00714783          	lbu	a5,7(sp)
800094aa:	c799                	beqz	a5,800094b8 <.L8>
        tmp |= QEIV2_CR_PHCALIZ_MASK;
800094ac:	4772                	lw	a4,28(sp)
800094ae:	002007b7          	lui	a5,0x200
800094b2:	8fd9                	or	a5,a5,a4
800094b4:	ce3e                	sw	a5,28(sp)
800094b6:	a039                	j	800094c4 <.L9>

800094b8 <.L8>:
        tmp &= ~QEIV2_CR_PHCALIZ_MASK;
800094b8:	4772                	lw	a4,28(sp)
800094ba:	ffe007b7          	lui	a5,0xffe00
800094be:	17fd                	addi	a5,a5,-1 # ffdfffff <__AHB_SRAM_segment_end__+0xfbf7fff>
800094c0:	8ff9                	and	a5,a5,a4
800094c2:	ce3e                	sw	a5,28(sp)

800094c4 <.L9>:
    if (ignore_ab) {
800094c4:	00614783          	lbu	a5,6(sp)
800094c8:	c799                	beqz	a5,800094d6 <.L10>
        tmp |= QEIV2_CR_Z_ONLY_EN_MASK;
800094ca:	4772                	lw	a4,28(sp)
800094cc:	001007b7          	lui	a5,0x100
800094d0:	8fd9                	or	a5,a5,a4
800094d2:	ce3e                	sw	a5,28(sp)
800094d4:	a039                	j	800094e2 <.L11>

800094d6 <.L10>:
        tmp &= ~QEIV2_CR_Z_ONLY_EN_MASK;
800094d6:	4772                	lw	a4,28(sp)
800094d8:	fff007b7          	lui	a5,0xfff00
800094dc:	17fd                	addi	a5,a5,-1 # ffefffff <__AHB_SRAM_segment_end__+0xfcf7fff>
800094de:	8ff9                	and	a5,a5,a4
800094e0:	ce3e                	sw	a5,28(sp)

800094e2 <.L11>:
    qeiv2_x->CR = tmp;
800094e2:	47b2                	lw	a5,12(sp)
800094e4:	4772                	lw	a4,28(sp)
800094e6:	c398                	sw	a4,0(a5)
}
800094e8:	0001                	nop
800094ea:	6105                	addi	sp,sp,32
800094ec:	8082                	ret

Disassembly of section .text.qeiv2_set_work_mode:

800094ee <qeiv2_set_work_mode>:
 *
 * @param[in] qeiv2_x QEIV2 base address, HPM_QEIV2x(x=0...n)
 * @param[in] mode @ref qeiv2_work_mode_t
 */
static inline void qeiv2_set_work_mode(QEIV2_Type *qeiv2_x, qeiv2_work_mode_t mode)
{
800094ee:	1141                	addi	sp,sp,-16
800094f0:	c62a                	sw	a0,12(sp)
800094f2:	87ae                	mv	a5,a1
800094f4:	00f105a3          	sb	a5,11(sp)
    qeiv2_x->CR = (qeiv2_x->CR & ~QEIV2_CR_ENCTYP_MASK) | QEIV2_CR_ENCTYP_SET(mode);
800094f8:	47b2                	lw	a5,12(sp)
800094fa:	439c                	lw	a5,0(a5)
800094fc:	ff87f713          	andi	a4,a5,-8
80009500:	00b14783          	lbu	a5,11(sp)
80009504:	8b9d                	andi	a5,a5,7
80009506:	8f5d                	or	a4,a4,a5
80009508:	47b2                	lw	a5,12(sp)
8000950a:	c398                	sw	a4,0(a5)
}
8000950c:	0001                	nop
8000950e:	0141                	addi	sp,sp,16
80009510:	8082                	ret

Disassembly of section .text.qeiv2_config_abz_uvw_signal_edge:

80009512 <qeiv2_config_abz_uvw_signal_edge>:
 * @param[in] sigz_en enable signal Z/W
 * @param[in] posedge_en enable rise edge
 * @param[in] negedge_en enable fall edge
 */
static inline void qeiv2_config_abz_uvw_signal_edge(QEIV2_Type *qeiv2_x, bool siga_en, bool sigb_en, bool sigz_en, bool posedge_en, bool negedge_en)
{
80009512:	1141                	addi	sp,sp,-16
80009514:	c62a                	sw	a0,12(sp)
80009516:	852e                	mv	a0,a1
80009518:	85b2                	mv	a1,a2
8000951a:	8636                	mv	a2,a3
8000951c:	86ba                	mv	a3,a4
8000951e:	873e                	mv	a4,a5
80009520:	87aa                	mv	a5,a0
80009522:	00f105a3          	sb	a5,11(sp)
80009526:	87ae                	mv	a5,a1
80009528:	00f10523          	sb	a5,10(sp)
8000952c:	87b2                	mv	a5,a2
8000952e:	00f104a3          	sb	a5,9(sp)
80009532:	87b6                	mv	a5,a3
80009534:	00f10423          	sb	a5,8(sp)
80009538:	87ba                	mv	a5,a4
8000953a:	00f103a3          	sb	a5,7(sp)
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
8000953e:	47b2                	lw	a5,12(sp)
80009540:	1007a783          	lw	a5,256(a5)
80009544:	fe07f713          	andi	a4,a5,-32
                                           | QEIV2_QEI_CFG_POSIDGE_EN_MASK | QEIV2_QEI_CFG_NEGEDGE_EN_MASK))
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80009548:	00b14683          	lbu	a3,11(sp)
8000954c:	00a14783          	lbu	a5,10(sp)
80009550:	0786                	slli	a5,a5,0x1
80009552:	8b89                	andi	a5,a5,2
80009554:	8edd                	or	a3,a3,a5
80009556:	00914783          	lbu	a5,9(sp)
8000955a:	078a                	slli	a5,a5,0x2
8000955c:	8b91                	andi	a5,a5,4
8000955e:	8edd                	or	a3,a3,a5
                     | QEIV2_QEI_CFG_POSIDGE_EN_SET(posedge_en) | QEIV2_QEI_CFG_NEGEDGE_EN_SET(negedge_en));
80009560:	00814783          	lbu	a5,8(sp)
80009564:	078e                	slli	a5,a5,0x3
80009566:	8ba1                	andi	a5,a5,8
80009568:	8edd                	or	a3,a3,a5
8000956a:	00714783          	lbu	a5,7(sp)
8000956e:	0792                	slli	a5,a5,0x4
80009570:	8bc1                	andi	a5,a5,16
80009572:	8fd5                	or	a5,a5,a3
                     | (QEIV2_QEI_CFG_SIGA_EN_SET(siga_en) | QEIV2_QEI_CFG_SIGB_EN_SET(sigb_en) | QEIV2_QEI_CFG_SIGZ_EN_SET(sigz_en)
80009574:	8f5d                	or	a4,a4,a5
    qeiv2_x->QEI_CFG = (qeiv2_x->QEI_CFG & ~(QEIV2_QEI_CFG_SIGA_EN_MASK | QEIV2_QEI_CFG_SIGB_EN_MASK | QEIV2_QEI_CFG_SIGZ_EN_MASK
80009576:	47b2                	lw	a5,12(sp)
80009578:	10e7a023          	sw	a4,256(a5)
}
8000957c:	0001                	nop
8000957e:	0141                	addi	sp,sp,16
80009580:	8082                	ret

Disassembly of section .text.console_init:

80009582 <console_init>:
#include "hpm_uart_drv.h"

static UART_Type* g_console_uart = NULL;

hpm_stat_t console_init(console_config_t *cfg)
{
80009582:	7139                	addi	sp,sp,-64
80009584:	de06                	sw	ra,60(sp)
80009586:	c62a                	sw	a0,12(sp)
    hpm_stat_t stat = status_fail;
80009588:	4785                	li	a5,1
8000958a:	d63e                	sw	a5,44(sp)

    /* disable buffer in standard library */
    setvbuf(stdin, NULL, _IONBF, 0);
8000958c:	8c41a783          	lw	a5,-1852(gp) # 12000c4 <stdin>
80009590:	4681                	li	a3,0
80009592:	4609                	li	a2,2
80009594:	4581                	li	a1,0
80009596:	853e                	mv	a0,a5
80009598:	2c95                	jal	8000980c <setvbuf>
    setvbuf(stdout, NULL, _IONBF, 0);
8000959a:	8c01a783          	lw	a5,-1856(gp) # 12000c0 <stdout>
8000959e:	4681                	li	a3,0
800095a0:	4609                	li	a2,2
800095a2:	4581                	li	a1,0
800095a4:	853e                	mv	a0,a5
800095a6:	249d                	jal	8000980c <setvbuf>

    if (cfg->type == CONSOLE_TYPE_UART) {
800095a8:	47b2                	lw	a5,12(sp)
800095aa:	439c                	lw	a5,0(a5)
800095ac:	e7b1                	bnez	a5,800095f8 <.L2>

800095ae <.LBB2>:
        uart_config_t config = {0};
800095ae:	c802                	sw	zero,16(sp)
800095b0:	ca02                	sw	zero,20(sp)
800095b2:	cc02                	sw	zero,24(sp)
800095b4:	ce02                	sw	zero,28(sp)
800095b6:	d002                	sw	zero,32(sp)
800095b8:	d202                	sw	zero,36(sp)
800095ba:	d402                	sw	zero,40(sp)
        uart_default_config((UART_Type *)cfg->base, &config);
800095bc:	47b2                	lw	a5,12(sp)
800095be:	43dc                	lw	a5,4(a5)
800095c0:	873e                	mv	a4,a5
800095c2:	081c                	addi	a5,sp,16
800095c4:	85be                	mv	a1,a5
800095c6:	853a                	mv	a0,a4
800095c8:	d53fe0ef          	jal	8000831a <uart_default_config>
        config.src_freq_in_hz = cfg->src_freq_in_hz;
800095cc:	47b2                	lw	a5,12(sp)
800095ce:	479c                	lw	a5,8(a5)
800095d0:	c83e                	sw	a5,16(sp)
        config.baudrate = cfg->baudrate;
800095d2:	47b2                	lw	a5,12(sp)
800095d4:	47dc                	lw	a5,12(a5)
800095d6:	ca3e                	sw	a5,20(sp)
        stat = uart_init((UART_Type *)cfg->base, &config);
800095d8:	47b2                	lw	a5,12(sp)
800095da:	43dc                	lw	a5,4(a5)
800095dc:	873e                	mv	a4,a5
800095de:	081c                	addi	a5,sp,16
800095e0:	85be                	mv	a1,a5
800095e2:	853a                	mv	a0,a4
800095e4:	945fb0ef          	jal	80004f28 <uart_init>
800095e8:	d62a                	sw	a0,44(sp)
        if (status_success == stat) {
800095ea:	57b2                	lw	a5,44(sp)
800095ec:	e791                	bnez	a5,800095f8 <.L2>
            g_console_uart = (UART_Type *)cfg->base;
800095ee:	47b2                	lw	a5,12(sp)
800095f0:	43dc                	lw	a5,4(a5)
800095f2:	873e                	mv	a4,a5
800095f4:	88e1a623          	sw	a4,-1908(gp) # 120008c <g_console_uart>

800095f8 <.L2>:
        }
    }

    return stat;
800095f8:	57b2                	lw	a5,44(sp)
}
800095fa:	853e                	mv	a0,a5
800095fc:	50f2                	lw	ra,60(sp)
800095fe:	6121                	addi	sp,sp,64
80009600:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_write:

80009602 <__SEGGER_RTL_X_file_write>:
__attribute__((used)) FILE *stdin  = &__SEGGER_RTL_stdin_file;  /* NOTE: Provide implementation of stdin for RTL. */
__attribute__((used)) FILE *stdout = &__SEGGER_RTL_stdout_file; /* NOTE: Provide implementation of stdout for RTL. */
__attribute__((used)) FILE *stderr = &__SEGGER_RTL_stderr_file; /* NOTE: Provide implementation of stderr for RTL. */

__attribute__((used)) int __SEGGER_RTL_X_file_write(__SEGGER_RTL_FILE *file, const char *data, unsigned int size)
{
80009602:	7179                	addi	sp,sp,-48
80009604:	d606                	sw	ra,44(sp)
80009606:	c62a                	sw	a0,12(sp)
80009608:	c42e                	sw	a1,8(sp)
8000960a:	c232                	sw	a2,4(sp)
    unsigned int count;
    (void)file;
    for (count = 0; count < size; count++) {
8000960c:	ce02                	sw	zero,28(sp)
8000960e:	a099                	j	80009654 <.L13>

80009610 <.L17>:
        if (data[count] == '\n') {
80009610:	4722                	lw	a4,8(sp)
80009612:	47f2                	lw	a5,28(sp)
80009614:	97ba                	add	a5,a5,a4
80009616:	0007c703          	lbu	a4,0(a5)
8000961a:	47a9                	li	a5,10
8000961c:	00f71b63          	bne	a4,a5,80009632 <.L20>
            while (status_success != uart_send_byte(g_console_uart, '\r')) {
80009620:	0001                	nop

80009622 <.L15>:
80009622:	88c1a783          	lw	a5,-1908(gp) # 120008c <g_console_uart>
80009626:	45b5                	li	a1,13
80009628:	853e                	mv	a0,a5
8000962a:	acffb0ef          	jal	800050f8 <uart_send_byte>
8000962e:	87aa                	mv	a5,a0
80009630:	fbed                	bnez	a5,80009622 <.L15>

80009632 <.L20>:
            }
        }
        while (status_success != uart_send_byte(g_console_uart, data[count])) {
80009632:	0001                	nop

80009634 <.L16>:
80009634:	88c1a683          	lw	a3,-1908(gp) # 120008c <g_console_uart>
80009638:	4722                	lw	a4,8(sp)
8000963a:	47f2                	lw	a5,28(sp)
8000963c:	97ba                	add	a5,a5,a4
8000963e:	0007c783          	lbu	a5,0(a5)
80009642:	85be                	mv	a1,a5
80009644:	8536                	mv	a0,a3
80009646:	ab3fb0ef          	jal	800050f8 <uart_send_byte>
8000964a:	87aa                	mv	a5,a0
8000964c:	f7e5                	bnez	a5,80009634 <.L16>
    for (count = 0; count < size; count++) {
8000964e:	47f2                	lw	a5,28(sp)
80009650:	0785                	addi	a5,a5,1
80009652:	ce3e                	sw	a5,28(sp)

80009654 <.L13>:
80009654:	4772                	lw	a4,28(sp)
80009656:	4792                	lw	a5,4(sp)
80009658:	faf76ce3          	bltu	a4,a5,80009610 <.L17>
        }
    }
    while (status_success != uart_flush(g_console_uart)) {
8000965c:	0001                	nop

8000965e <.L18>:
8000965e:	88c1a783          	lw	a5,-1908(gp) # 120008c <g_console_uart>
80009662:	853e                	mv	a0,a5
80009664:	faffe0ef          	jal	80008612 <uart_flush>
80009668:	87aa                	mv	a5,a0
8000966a:	fbf5                	bnez	a5,8000965e <.L18>
    }
    return count;
8000966c:	47f2                	lw	a5,28(sp)

}
8000966e:	853e                	mv	a0,a5
80009670:	50b2                	lw	ra,44(sp)
80009672:	6145                	addi	sp,sp,48
80009674:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_stat:

80009676 <__SEGGER_RTL_X_file_stat>:
    }
    return 1;
}

__attribute__((used)) int __SEGGER_RTL_X_file_stat(__SEGGER_RTL_FILE *stream)
{
80009676:	1141                	addi	sp,sp,-16
80009678:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 0;
8000967a:	4781                	li	a5,0
}
8000967c:	853e                	mv	a0,a5
8000967e:	0141                	addi	sp,sp,16
80009680:	8082                	ret

Disassembly of section .text.__SEGGER_RTL_X_file_bufsize:

80009682 <__SEGGER_RTL_X_file_bufsize>:

__attribute__((used)) int __SEGGER_RTL_X_file_bufsize(__SEGGER_RTL_FILE *stream)
{
80009682:	1141                	addi	sp,sp,-16
80009684:	c62a                	sw	a0,12(sp)
    (void) stream;
    return 1;
80009686:	4785                	li	a5,1
}
80009688:	853e                	mv	a0,a5
8000968a:	0141                	addi	sp,sp,16
8000968c:	8082                	ret

Disassembly of section .text.qeiv2_get_current_count:

8000968e <qeiv2_get_current_count>:
{
8000968e:	1141                	addi	sp,sp,-16
80009690:	c62a                	sw	a0,12(sp)
80009692:	87ae                	mv	a5,a1
80009694:	00f105a3          	sb	a5,11(sp)
    return *(&qeiv2_x->COUNT[QEIV2_COUNT_CURRENT].Z + type);
80009698:	47b2                	lw	a5,12(sp)
8000969a:	03078713          	addi	a4,a5,48
8000969e:	00b14783          	lbu	a5,11(sp)
800096a2:	078a                	slli	a5,a5,0x2
800096a4:	97ba                	add	a5,a5,a4
800096a6:	439c                	lw	a5,0(a5)
}
800096a8:	853e                	mv	a0,a5
800096aa:	0141                	addi	sp,sp,16
800096ac:	8082                	ret

Disassembly of section .text.qeiv2_get_current_phase_phcnt:

800096ae <qeiv2_get_current_phase_phcnt>:
{
800096ae:	1101                	addi	sp,sp,-32
800096b0:	ce06                	sw	ra,28(sp)
800096b2:	c62a                	sw	a0,12(sp)
    return QEIV2_COUNT_PH_PHCNT_GET(qeiv2_get_current_count(qeiv2_x, qeiv2_counter_type_phase));
800096b4:	4585                	li	a1,1
800096b6:	4532                	lw	a0,12(sp)
800096b8:	3fd9                	jal	8000968e <qeiv2_get_current_count>
800096ba:	872a                	mv	a4,a0
800096bc:	002007b7          	lui	a5,0x200
800096c0:	17fd                	addi	a5,a5,-1 # 1fffff <__AXI_SRAM_segment_size__+0x17ffff>
800096c2:	8ff9                	and	a5,a5,a4
}
800096c4:	853e                	mv	a0,a5
800096c6:	40f2                	lw	ra,28(sp)
800096c8:	6105                	addi	sp,sp,32
800096ca:	8082                	ret

Disassembly of section .text.libc.__riscv_save_12:

800096cc <__riscv_save_12>:
800096cc:	7139                	addi	sp,sp,-64
800096ce:	4301                	li	t1,0
800096d0:	c66e                	sw	s11,12(sp)
800096d2:	a019                	j	800096d8 <.L__riscv_save_s10_down>

800096d4 <__riscv_save_10>:
800096d4:	7139                	addi	sp,sp,-64
800096d6:	4341                	li	t1,16

800096d8 <.L__riscv_save_s10_down>:
800096d8:	c86a                	sw	s10,16(sp)
800096da:	ca66                	sw	s9,20(sp)
800096dc:	cc62                	sw	s8,24(sp)
800096de:	ce5e                	sw	s7,28(sp)
800096e0:	a021                	j	800096e8 <.L__riscv_save_s6_down>

800096e2 <__riscv_save_4>:
800096e2:	7139                	addi	sp,sp,-64
800096e4:	02000313          	li	t1,32

800096e8 <.L__riscv_save_s6_down>:
800096e8:	d05a                	sw	s6,32(sp)
800096ea:	d256                	sw	s5,36(sp)
800096ec:	d452                	sw	s4,40(sp)
800096ee:	d64e                	sw	s3,44(sp)
800096f0:	d84a                	sw	s2,48(sp)
800096f2:	da26                	sw	s1,52(sp)
800096f4:	dc22                	sw	s0,56(sp)
800096f6:	de06                	sw	ra,60(sp)
800096f8:	911a                	add	sp,sp,t1
800096fa:	8282                	jr	t0

Disassembly of section .text.libc.__riscv_restore_12:

800096fc <__riscv_restore_12>:
800096fc:	4db2                	lw	s11,12(sp)
800096fe:	0141                	addi	sp,sp,16

80009700 <__riscv_restore_11>:
80009700:	4d02                	lw	s10,0(sp)

80009702 <__riscv_restore_10>:
80009702:	4c92                	lw	s9,4(sp)

80009704 <__riscv_restore_9>:
80009704:	4c22                	lw	s8,8(sp)

80009706 <__riscv_restore_8>:
80009706:	4bb2                	lw	s7,12(sp)
80009708:	0141                	addi	sp,sp,16

8000970a <__riscv_restore_7>:
8000970a:	4b02                	lw	s6,0(sp)

8000970c <__riscv_restore_6>:
8000970c:	4a92                	lw	s5,4(sp)

8000970e <__riscv_restore_5>:
8000970e:	4a22                	lw	s4,8(sp)

80009710 <__riscv_restore_4>:
80009710:	49b2                	lw	s3,12(sp)
80009712:	0141                	addi	sp,sp,16

80009714 <__riscv_restore_3>:
80009714:	4902                	lw	s2,0(sp)

80009716 <__riscv_restore_2>:
80009716:	4492                	lw	s1,4(sp)

80009718 <__riscv_restore_1>:
80009718:	4422                	lw	s0,8(sp)

8000971a <__riscv_restore_0>:
8000971a:	40b2                	lw	ra,12(sp)
8000971c:	0141                	addi	sp,sp,16
8000971e:	8082                	ret

Disassembly of section .text.libc.itoa:

80009720 <itoa>:
80009720:	1141                	addi	sp,sp,-16
80009722:	c606                	sw	ra,12(sp)
80009724:	c422                	sw	s0,8(sp)
80009726:	842e                	mv	s0,a1
80009728:	00055963          	bgez	a0,8000973a <itoa+0x1a>
8000972c:	45a9                	li	a1,10
8000972e:	00b61663          	bne	a2,a1,8000973a <itoa+0x1a>
80009732:	4629                	li	a2,10
80009734:	4685                	li	a3,1
80009736:	85a2                	mv	a1,s0
80009738:	a019                	j	8000973e <itoa+0x1e>
8000973a:	85a2                	mv	a1,s0
8000973c:	4681                	li	a3,0
8000973e:	b76fc0ef          	jal	80005ab4 <__SEGGER_RTL_xtoa>
80009742:	8522                	mv	a0,s0
80009744:	40b2                	lw	ra,12(sp)
80009746:	4422                	lw	s0,8(sp)
80009748:	0141                	addi	sp,sp,16
8000974a:	8082                	ret

Disassembly of section .text.libc.abort:

8000974c <abort>:
8000974c:	1141                	addi	sp,sp,-16
8000974e:	c606                	sw	ra,12(sp)
80009750:	4501                	li	a0,0
80009752:	2011                	jal	80009756 <raise>
80009754:	bff5                	j	80009750 <abort+0x4>

Disassembly of section .text.libc.raise:

80009756 <raise>:
80009756:	1141                	addi	sp,sp,-16
80009758:	c606                	sw	ra,12(sp)
8000975a:	4615                	li	a2,5
8000975c:	55fd                	li	a1,-1
8000975e:	02a66f63          	bltu	a2,a0,8000979c <raise+0x46>
80009762:	00251693          	slli	a3,a0,0x2
80009766:	84018613          	addi	a2,gp,-1984 # 1200040 <__SEGGER_RTL_aSigTab>
8000976a:	96b2                	add	a3,a3,a2
8000976c:	4290                	lw	a2,0(a3)
8000976e:	80006737          	lui	a4,0x80006
80009772:	b7470713          	addi	a4,a4,-1164 # 80005b74 <__SEGGER_RTL_SIGNAL_SIG_IGN>
80009776:	c298                	sw	a4,0(a3)
80009778:	c615                	beqz	a2,800097a4 <raise+0x4e>
8000977a:	800067b7          	lui	a5,0x80006
8000977e:	b7278793          	addi	a5,a5,-1166 # 80005b72 <__SEGGER_RTL_SIGNAL_SIG_ERR>
80009782:	00f60d63          	beq	a2,a5,8000979c <raise+0x46>
80009786:	00e60a63          	beq	a2,a4,8000979a <raise+0x44>
8000978a:	800065b7          	lui	a1,0x80006
8000978e:	b7058593          	addi	a1,a1,-1168 # 80005b70 <__SEGGER_RTL_SIGNAL_SIG_DFL>
80009792:	00b60963          	beq	a2,a1,800097a4 <raise+0x4e>
80009796:	c28c                	sw	a1,0(a3)
80009798:	9602                	jalr	a2
8000979a:	4581                	li	a1,0
8000979c:	852e                	mv	a0,a1
8000979e:	40b2                	lw	ra,12(sp)
800097a0:	0141                	addi	sp,sp,16
800097a2:	8082                	ret
800097a4:	4505                	li	a0,1
800097a6:	8bff90ef          	jal	80003064 <exit>

Disassembly of section .text.libc.__SEGGER_RTL_puts_no_nl:

800097aa <__SEGGER_RTL_puts_no_nl>:
800097aa:	1141                	addi	sp,sp,-16
800097ac:	c606                	sw	ra,12(sp)
800097ae:	c422                	sw	s0,8(sp)
800097b0:	c226                	sw	s1,4(sp)
800097b2:	8c01a403          	lw	s0,-1856(gp) # 12000c0 <stdout>
800097b6:	84aa                	mv	s1,a0
800097b8:	35f000ef          	jal	8000a316 <strlen>
800097bc:	862a                	mv	a2,a0
800097be:	8522                	mv	a0,s0
800097c0:	85a6                	mv	a1,s1
800097c2:	40b2                	lw	ra,12(sp)
800097c4:	4422                	lw	s0,8(sp)
800097c6:	4492                	lw	s1,4(sp)
800097c8:	0141                	addi	sp,sp,16
800097ca:	bd25                	j	80009602 <__SEGGER_RTL_X_file_write>

Disassembly of section .text.libc.fwrite:

800097cc <fwrite>:
800097cc:	1101                	addi	sp,sp,-32
800097ce:	ce06                	sw	ra,28(sp)
800097d0:	cc22                	sw	s0,24(sp)
800097d2:	ca26                	sw	s1,20(sp)
800097d4:	c84a                	sw	s2,16(sp)
800097d6:	c64e                	sw	s3,12(sp)
800097d8:	84b6                	mv	s1,a3
800097da:	89b2                	mv	s3,a2
800097dc:	842e                	mv	s0,a1
800097de:	892a                	mv	s2,a0
800097e0:	8536                	mv	a0,a3
800097e2:	3d51                	jal	80009676 <__SEGGER_RTL_X_file_stat>
800097e4:	00054663          	bltz	a0,800097f0 <fwrite+0x24>
800097e8:	02898633          	mul	a2,s3,s0
800097ec:	00867463          	bgeu	a2,s0,800097f4 <fwrite+0x28>
800097f0:	4501                	li	a0,0
800097f2:	a031                	j	800097fe <fwrite+0x32>
800097f4:	8526                	mv	a0,s1
800097f6:	85ca                	mv	a1,s2
800097f8:	3529                	jal	80009602 <__SEGGER_RTL_X_file_write>
800097fa:	02855533          	divu	a0,a0,s0
800097fe:	40f2                	lw	ra,28(sp)
80009800:	4462                	lw	s0,24(sp)
80009802:	44d2                	lw	s1,20(sp)
80009804:	4942                	lw	s2,16(sp)
80009806:	49b2                	lw	s3,12(sp)
80009808:	6105                	addi	sp,sp,32
8000980a:	8082                	ret

Disassembly of section .text.libc.setvbuf:

8000980c <setvbuf>:
8000980c:	4501                	li	a0,0
8000980e:	8082                	ret

Disassembly of section .text.libc.__fixunssfdi:

80009810 <__fixunssfdi>:
80009810:	e0050553          	fmv.x.w	a0,fa0
80009814:	04054a63          	bltz	a0,80009868 <.L__fixunssfdi_zero_result>
80009818:	00151613          	slli	a2,a0,0x1
8000981c:	8261                	srli	a2,a2,0x18
8000981e:	f8160613          	addi	a2,a2,-127
80009822:	04064363          	bltz	a2,80009868 <.L__fixunssfdi_zero_result>
80009826:	800006b7          	lui	a3,0x80000
8000982a:	02000293          	li	t0,32
8000982e:	00565b63          	bge	a2,t0,80009844 <.L__fixunssfdi_long_shift>
80009832:	40c00633          	neg	a2,a2
80009836:	067d                	addi	a2,a2,31
80009838:	0522                	slli	a0,a0,0x8
8000983a:	8d55                	or	a0,a0,a3
8000983c:	00c55533          	srl	a0,a0,a2
80009840:	4581                	li	a1,0
80009842:	8082                	ret

80009844 <.L__fixunssfdi_long_shift>:
80009844:	40c00633          	neg	a2,a2
80009848:	03f60613          	addi	a2,a2,63
8000984c:	02064163          	bltz	a2,8000986e <.L__fixunssfdi_overflow_result>
80009850:	00851593          	slli	a1,a0,0x8
80009854:	8dd5                	or	a1,a1,a3
80009856:	4501                	li	a0,0
80009858:	c619                	beqz	a2,80009866 <.L__fixunssfdi_shift_32>
8000985a:	40c006b3          	neg	a3,a2
8000985e:	00d59533          	sll	a0,a1,a3
80009862:	00c5d5b3          	srl	a1,a1,a2

80009866 <.L__fixunssfdi_shift_32>:
80009866:	8082                	ret

80009868 <.L__fixunssfdi_zero_result>:
80009868:	4501                	li	a0,0
8000986a:	4581                	li	a1,0
8000986c:	8082                	ret

8000986e <.L__fixunssfdi_overflow_result>:
8000986e:	557d                	li	a0,-1
80009870:	55fd                	li	a1,-1
80009872:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ldouble_to_double:

80009874 <__SEGGER_RTL_ldouble_to_double>:
80009874:	00169793          	slli	a5,a3,0x1
80009878:	453d                	li	a0,15
8000987a:	83c5                	srli	a5,a5,0x11
8000987c:	052a                	slli	a0,a0,0xa
8000987e:	80000837          	lui	a6,0x80000
80009882:	00f56663          	bltu	a0,a5,8000988e <__SEGGER_RTL_ldouble_to_double+0x1a>
80009886:	4501                	li	a0,0
80009888:	0106f5b3          	and	a1,a3,a6
8000988c:	8082                	ret
8000988e:	5545                	li	a0,-15
80009890:	6711                	lui	a4,0x4
80009892:	052a                	slli	a0,a0,0xa
80009894:	953e                	add	a0,a0,a5
80009896:	3ff70713          	addi	a4,a4,1023 # 43ff <__HEAPSIZE__+0x3ff>
8000989a:	83a9                	srli	a5,a5,0xa
8000989c:	00e50963          	beq	a0,a4,800098ae <__SEGGER_RTL_ldouble_to_double+0x3a>
800098a0:	0117b713          	sltiu	a4,a5,17
800098a4:	40e00733          	neg	a4,a4
800098a8:	8ef9                	and	a3,a3,a4
800098aa:	8e79                	and	a2,a2,a4
800098ac:	8df9                	and	a1,a1,a4
800098ae:	4741                	li	a4,16
800098b0:	00f77463          	bgeu	a4,a5,800098b8 <__SEGGER_RTL_ldouble_to_double+0x44>
800098b4:	7ff00513          	li	a0,2047
800098b8:	0106f733          	and	a4,a3,a6
800098bc:	0552                	slli	a0,a0,0x14
800098be:	8d59                	or	a0,a0,a4
800098c0:	01c65713          	srli	a4,a2,0x1c
800098c4:	0692                	slli	a3,a3,0x4
800098c6:	0612                	slli	a2,a2,0x4
800098c8:	01c5d793          	srli	a5,a1,0x1c
800098cc:	8ed9                	or	a3,a3,a4
800098ce:	06b2                	slli	a3,a3,0xc
800098d0:	00c6d593          	srli	a1,a3,0xc
800098d4:	8dc9                	or	a1,a1,a0
800098d6:	00f66533          	or	a0,a2,a5
800098da:	8082                	ret

Disassembly of section .text.libc.__trunctfsf2:

800098dc <__trunctfsf2>:
800098dc:	1141                	addi	sp,sp,-16
800098de:	c606                	sw	ra,12(sp)
800098e0:	4118                	lw	a4,0(a0)
800098e2:	414c                	lw	a1,4(a0)
800098e4:	4510                	lw	a2,8(a0)
800098e6:	4554                	lw	a3,12(a0)
800098e8:	853a                	mv	a0,a4
800098ea:	3769                	jal	80009874 <__SEGGER_RTL_ldouble_to_double>
800098ec:	b8afc0ef          	jal	80005c76 <__truncdfsf2>
800098f0:	40b2                	lw	ra,12(sp)
800098f2:	0141                	addi	sp,sp,16
800098f4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_float32_signbit:

800098f6 <__SEGGER_RTL_float32_signbit>:
800098f6:	e0050553          	fmv.x.w	a0,fa0
800098fa:	817d                	srli	a0,a0,0x1f
800098fc:	8082                	ret

Disassembly of section .text.libc.ldexpf:

800098fe <ldexpf>:
800098fe:	e00505d3          	fmv.x.w	a1,fa0
80009902:	00159613          	slli	a2,a1,0x1
80009906:	8261                	srli	a2,a2,0x18
80009908:	f0160693          	addi	a3,a2,-255
8000990c:	f0200713          	li	a4,-254
80009910:	02e6ec63          	bltu	a3,a4,80009948 <ldexpf+0x4a>
80009914:	9532                	add	a0,a0,a2
80009916:	fff50613          	addi	a2,a0,-1 # f03fffff <__AHB_SRAM_segment_end__+0x1f7fff>
8000991a:	0fd00693          	li	a3,253
8000991e:	00c6e963          	bltu	a3,a2,80009930 <ldexpf+0x32>
80009922:	80800637          	lui	a2,0x80800
80009926:	167d                	addi	a2,a2,-1 # 807fffff <__FLASH_segment_used_end__+0x7f4fb7>
80009928:	8df1                	and	a1,a1,a2
8000992a:	055e                	slli	a0,a0,0x17
8000992c:	8d4d                	or	a0,a0,a1
8000992e:	a819                	j	80009944 <ldexpf+0x46>
80009930:	00152513          	slti	a0,a0,1
80009934:	80000637          	lui	a2,0x80000
80009938:	8df1                	and	a1,a1,a2
8000993a:	157d                	addi	a0,a0,-1
8000993c:	7f800637          	lui	a2,0x7f800
80009940:	8d71                	and	a0,a0,a2
80009942:	8d4d                	or	a0,a0,a1
80009944:	f0050553          	fmv.w.x	fa0,a0
80009948:	8082                	ret

Disassembly of section .text.libc.floorf:

8000994a <floorf>:
8000994a:	e0050553          	fmv.x.w	a0,fa0
8000994e:	e00515d3          	fclass.s	a1,fa0
80009952:	00151613          	slli	a2,a0,0x1
80009956:	3bd5f693          	andi	a3,a1,957
8000995a:	01865593          	srli	a1,a2,0x18
8000995e:	eea9                	bnez	a3,800099b8 <floorf+0x6e>
80009960:	07e00613          	li	a2,126
80009964:	00b66763          	bltu	a2,a1,80009972 <floorf+0x28>
80009968:	04055563          	bgez	a0,800099b2 <floorf+0x68>
8000996c:	bf800537          	lui	a0,0xbf800
80009970:	a835                	j	800099ac <floorf+0x62>
80009972:	09500613          	li	a2,149
80009976:	02b66d63          	bltu	a2,a1,800099b0 <floorf+0x66>
8000997a:	f8158593          	addi	a1,a1,-127
8000997e:	ff800637          	lui	a2,0xff800
80009982:	00052693          	slti	a3,a0,0
80009986:	40b65633          	sra	a2,a2,a1
8000998a:	8e69                	and	a2,a2,a0
8000998c:	00b51533          	sll	a0,a0,a1
80009990:	0016c693          	xori	a3,a3,1
80009994:	0526                	slli	a0,a0,0x9
80009996:	8125                	srli	a0,a0,0x9
80009998:	00153513          	seqz	a0,a0
8000999c:	8d55                	or	a0,a0,a3
8000999e:	008006b7          	lui	a3,0x800
800099a2:	00b6d5b3          	srl	a1,a3,a1
800099a6:	157d                	addi	a0,a0,-1 # bf7fffff <__FLASH_segment_end__+0x3e7fffff>
800099a8:	8d6d                	and	a0,a0,a1
800099aa:	9532                	add	a0,a0,a2
800099ac:	f0050553          	fmv.w.x	fa0,a0
800099b0:	8082                	ret
800099b2:	f0000553          	fmv.w.x	fa0,zero
800099b6:	8082                	ret
800099b8:	f9f5                	bnez	a1,800099ac <floorf+0x62>
800099ba:	800005b7          	lui	a1,0x80000
800099be:	8d6d                	and	a0,a0,a1
800099c0:	b7f5                	j	800099ac <floorf+0x62>

Disassembly of section .text.libc.__udivdi3:

800099c2 <__udivdi3>:
800099c2:	872e                	mv	a4,a1
800099c4:	e2b1                	bnez	a3,80009a08 <__udivdi3+0x46>
800099c6:	2a070863          	beqz	a4,80009c76 <__udivdi3+0x2b4>
800099ca:	01865793          	srli	a5,a2,0x18
800099ce:	8fd5                	or	a5,a5,a3
800099d0:	ef85                	bnez	a5,80009a08 <__udivdi3+0x46>
800099d2:	00563813          	sltiu	a6,a2,5
800099d6:	0016b793          	seqz	a5,a3
800099da:	0107f7b3          	and	a5,a5,a6
800099de:	3c078363          	beqz	a5,80009da4 <__udivdi3+0x3e2>
800099e2:	4689                	li	a3,2
800099e4:	3ec6ce63          	blt	a3,a2,80009de0 <__udivdi3+0x41e>
800099e8:	4785                	li	a5,1
800099ea:	86aa                	mv	a3,a0
800099ec:	28f60f63          	beq	a2,a5,80009c8a <__udivdi3+0x2c8>
800099f0:	4681                	li	a3,0
800099f2:	4789                	li	a5,2
800099f4:	4701                	li	a4,0
800099f6:	28f61a63          	bne	a2,a5,80009c8a <__udivdi3+0x2c8>
800099fa:	8105                	srli	a0,a0,0x1
800099fc:	01f59693          	slli	a3,a1,0x1f
80009a00:	8ec9                	or	a3,a3,a0
80009a02:	0015d713          	srli	a4,a1,0x1
80009a06:	a451                	j	80009c8a <__udivdi3+0x2c8>
80009a08:	14068e63          	beqz	a3,80009b64 <__udivdi3+0x1a2>
80009a0c:	0106d813          	srli	a6,a3,0x10
80009a10:	00155293          	srli	t0,a0,0x1
80009a14:	01f59713          	slli	a4,a1,0x1f
80009a18:	0015d893          	srli	a7,a1,0x1
80009a1c:	00165313          	srli	t1,a2,0x1
80009a20:	8000a3b7          	lui	t2,0x8000a
80009a24:	eae38393          	addi	t2,t2,-338 # 80009eae <__SEGGER_RTL_Moeller_inverse_lut>
80009a28:	00183793          	seqz	a5,a6
80009a2c:	00e2e2b3          	or	t0,t0,a4
80009a30:	00479813          	slli	a6,a5,0x4
80009a34:	010697b3          	sll	a5,a3,a6
80009a38:	0187d713          	srli	a4,a5,0x18
80009a3c:	00173713          	seqz	a4,a4
80009a40:	070e                	slli	a4,a4,0x3
80009a42:	00e79e33          	sll	t3,a5,a4
80009a46:	00e86833          	or	a6,a6,a4
80009a4a:	01ce5793          	srli	a5,t3,0x1c
80009a4e:	0017b793          	seqz	a5,a5
80009a52:	078a                	slli	a5,a5,0x2
80009a54:	00fe1e33          	sll	t3,t3,a5
80009a58:	00f86833          	or	a6,a6,a5
80009a5c:	01ee5713          	srli	a4,t3,0x1e
80009a60:	00173713          	seqz	a4,a4
80009a64:	0706                	slli	a4,a4,0x1
80009a66:	00ee17b3          	sll	a5,t3,a4
80009a6a:	00e86733          	or	a4,a6,a4
80009a6e:	fff7c793          	not	a5,a5
80009a72:	83fd                	srli	a5,a5,0x1f
80009a74:	8f5d                	or	a4,a4,a5
80009a76:	00e697b3          	sll	a5,a3,a4
80009a7a:	01f74813          	xori	a6,a4,31
80009a7e:	01035733          	srl	a4,t1,a6
80009a82:	00e7efb3          	or	t6,a5,a4
80009a86:	001ff313          	andi	t1,t6,1
80009a8a:	016fd713          	srli	a4,t6,0x16
80009a8e:	0706                	slli	a4,a4,0x1
80009a90:	971e                	add	a4,a4,t2
80009a92:	c0075383          	lhu	t2,-1024(a4)
80009a96:	00bfd713          	srli	a4,t6,0xb
80009a9a:	001fde13          	srli	t3,t6,0x1
80009a9e:	00170e93          	addi	t4,a4,1
80009aa2:	02738733          	mul	a4,t2,t2
80009aa6:	03d73eb3          	mulhu	t4,a4,t4
80009aaa:	8f7e                	mv	t5,t6
80009aac:	9e1a                	add	t3,t3,t1
80009aae:	40600333          	neg	t1,t1
80009ab2:	0392                	slli	t2,t2,0x4
80009ab4:	fffec713          	not	a4,t4
80009ab8:	93ba                	add	t2,t2,a4
80009aba:	0013d713          	srli	a4,t2,0x1
80009abe:	00e37333          	and	t1,t1,a4
80009ac2:	87fe                	mv	a5,t6
80009ac4:	03c38733          	mul	a4,t2,t3
80009ac8:	40e30733          	sub	a4,t1,a4
80009acc:	00f39313          	slli	t1,t2,0xf
80009ad0:	02e3b733          	mulhu	a4,t2,a4
80009ad4:	8305                	srli	a4,a4,0x1
80009ad6:	00e30e33          	add	t3,t1,a4
80009ada:	03fe0333          	mul	t1,t3,t6
80009ade:	03fe33b3          	mulhu	t2,t3,t6
80009ae2:	9f1a                	add	t5,t5,t1
80009ae4:	006f3733          	sltu	a4,t5,t1
80009ae8:	97ba                	add	a5,a5,a4
80009aea:	979e                	add	a5,a5,t2
80009aec:	40fe0733          	sub	a4,t3,a5
80009af0:	03173333          	mulhu	t1,a4,a7
80009af4:	03170733          	mul	a4,a4,a7
80009af8:	00e283b3          	add	t2,t0,a4
80009afc:	0053b7b3          	sltu	a5,t2,t0
80009b00:	989a                	add	a7,a7,t1
80009b02:	00f88333          	add	t1,a7,a5
80009b06:	00130893          	addi	a7,t1,1
80009b0a:	03f887b3          	mul	a5,a7,t6
80009b0e:	40f287b3          	sub	a5,t0,a5
80009b12:	00f3b733          	sltu	a4,t2,a5
80009b16:	40e00733          	neg	a4,a4
80009b1a:	01f772b3          	and	t0,a4,t6
80009b1e:	92be                	add	t0,t0,a5
80009b20:	00f3e363          	bltu	t2,a5,80009b26 <__udivdi3+0x164>
80009b24:	8346                	mv	t1,a7
80009b26:	01f2b733          	sltu	a4,t0,t6
80009b2a:	00174713          	xori	a4,a4,1
80009b2e:	971a                	add	a4,a4,t1
80009b30:	01075733          	srl	a4,a4,a6
80009b34:	fff70793          	addi	a5,a4,-1
80009b38:	00f73733          	sltu	a4,a4,a5
80009b3c:	177d                	addi	a4,a4,-1
80009b3e:	8ff9                	and	a5,a5,a4
80009b40:	02f68833          	mul	a6,a3,a5
80009b44:	02f638b3          	mulhu	a7,a2,a5
80009b48:	02f60733          	mul	a4,a2,a5
80009b4c:	9846                	add	a6,a6,a7
80009b4e:	41058833          	sub	a6,a1,a6
80009b52:	00e535b3          	sltu	a1,a0,a4
80009b56:	40b805b3          	sub	a1,a6,a1
80009b5a:	12d58163          	beq	a1,a3,80009c7c <__udivdi3+0x2ba>
80009b5e:	00d5b533          	sltu	a0,a1,a3
80009b62:	a205                	j	80009c82 <__udivdi3+0x2c0>
80009b64:	10070963          	beqz	a4,80009c76 <__udivdi3+0x2b4>
80009b68:	12c77463          	bgeu	a4,a2,80009c90 <__udivdi3+0x2ce>
80009b6c:	01065693          	srli	a3,a2,0x10
80009b70:	00155893          	srli	a7,a0,0x1
80009b74:	8000a837          	lui	a6,0x8000a
80009b78:	eae80813          	addi	a6,a6,-338 # 80009eae <__SEGGER_RTL_Moeller_inverse_lut>
80009b7c:	0016b693          	seqz	a3,a3
80009b80:	0692                	slli	a3,a3,0x4
80009b82:	00d61733          	sll	a4,a2,a3
80009b86:	01875793          	srli	a5,a4,0x18
80009b8a:	0017b793          	seqz	a5,a5
80009b8e:	078e                	slli	a5,a5,0x3
80009b90:	00f71733          	sll	a4,a4,a5
80009b94:	8edd                	or	a3,a3,a5
80009b96:	01c75793          	srli	a5,a4,0x1c
80009b9a:	0017b793          	seqz	a5,a5
80009b9e:	078a                	slli	a5,a5,0x2
80009ba0:	00f71733          	sll	a4,a4,a5
80009ba4:	8edd                	or	a3,a3,a5
80009ba6:	01e75793          	srli	a5,a4,0x1e
80009baa:	0017b793          	seqz	a5,a5
80009bae:	0786                	slli	a5,a5,0x1
80009bb0:	00f71733          	sll	a4,a4,a5
80009bb4:	8edd                	or	a3,a3,a5
80009bb6:	fff74713          	not	a4,a4
80009bba:	837d                	srli	a4,a4,0x1f
80009bbc:	8ed9                	or	a3,a3,a4
80009bbe:	00d59733          	sll	a4,a1,a3
80009bc2:	01f6c793          	xori	a5,a3,31
80009bc6:	00d512b3          	sll	t0,a0,a3
80009bca:	00d616b3          	sll	a3,a2,a3
80009bce:	00f8d633          	srl	a2,a7,a5
80009bd2:	0016f593          	andi	a1,a3,1
80009bd6:	00b6d793          	srli	a5,a3,0xb
80009bda:	0166d513          	srli	a0,a3,0x16
80009bde:	0506                	slli	a0,a0,0x1
80009be0:	9542                	add	a0,a0,a6
80009be2:	c0055503          	lhu	a0,-1024(a0)
80009be6:	0016d813          	srli	a6,a3,0x1
80009bea:	00c768b3          	or	a7,a4,a2
80009bee:	0785                	addi	a5,a5,1
80009bf0:	02a50733          	mul	a4,a0,a0
80009bf4:	02f73733          	mulhu	a4,a4,a5
80009bf8:	87b6                	mv	a5,a3
80009bfa:	982e                	add	a6,a6,a1
80009bfc:	40b005b3          	neg	a1,a1
80009c00:	0512                	slli	a0,a0,0x4
80009c02:	fff74713          	not	a4,a4
80009c06:	953a                	add	a0,a0,a4
80009c08:	00155713          	srli	a4,a0,0x1
80009c0c:	8df9                	and	a1,a1,a4
80009c0e:	8736                	mv	a4,a3
80009c10:	03050633          	mul	a2,a0,a6
80009c14:	8d91                	sub	a1,a1,a2
80009c16:	00f51613          	slli	a2,a0,0xf
80009c1a:	02b53533          	mulhu	a0,a0,a1
80009c1e:	8105                	srli	a0,a0,0x1
80009c20:	9532                	add	a0,a0,a2
80009c22:	02d505b3          	mul	a1,a0,a3
80009c26:	02d53633          	mulhu	a2,a0,a3
80009c2a:	97ae                	add	a5,a5,a1
80009c2c:	00b7b5b3          	sltu	a1,a5,a1
80009c30:	972e                	add	a4,a4,a1
80009c32:	9732                	add	a4,a4,a2
80009c34:	8d19                	sub	a0,a0,a4
80009c36:	031535b3          	mulhu	a1,a0,a7
80009c3a:	03150533          	mul	a0,a0,a7
80009c3e:	00a28733          	add	a4,t0,a0
80009c42:	00573533          	sltu	a0,a4,t0
80009c46:	95c6                	add	a1,a1,a7
80009c48:	952e                	add	a0,a0,a1
80009c4a:	00150613          	addi	a2,a0,1
80009c4e:	02d605b3          	mul	a1,a2,a3
80009c52:	40b287b3          	sub	a5,t0,a1
80009c56:	00f735b3          	sltu	a1,a4,a5
80009c5a:	40b005b3          	neg	a1,a1
80009c5e:	8df5                	and	a1,a1,a3
80009c60:	95be                	add	a1,a1,a5
80009c62:	00f76363          	bltu	a4,a5,80009c68 <__udivdi3+0x2a6>
80009c66:	8532                	mv	a0,a2
80009c68:	4701                	li	a4,0
80009c6a:	00d5b5b3          	sltu	a1,a1,a3
80009c6e:	0015c693          	xori	a3,a1,1
80009c72:	96aa                	add	a3,a3,a0
80009c74:	a819                	j	80009c8a <__udivdi3+0x2c8>
80009c76:	02c556b3          	divu	a3,a0,a2
80009c7a:	a801                	j	80009c8a <__udivdi3+0x2c8>
80009c7c:	8d19                	sub	a0,a0,a4
80009c7e:	00c53533          	sltu	a0,a0,a2
80009c82:	4701                	li	a4,0
80009c84:	00154693          	xori	a3,a0,1
80009c88:	96be                	add	a3,a3,a5
80009c8a:	8536                	mv	a0,a3
80009c8c:	85ba                	mv	a1,a4
80009c8e:	8082                	ret
80009c90:	02c758b3          	divu	a7,a4,a2
80009c94:	01065693          	srli	a3,a2,0x10
80009c98:	00155293          	srli	t0,a0,0x1
80009c9c:	8000a837          	lui	a6,0x8000a
80009ca0:	eae80813          	addi	a6,a6,-338 # 80009eae <__SEGGER_RTL_Moeller_inverse_lut>
80009ca4:	0016b693          	seqz	a3,a3
80009ca8:	02c885b3          	mul	a1,a7,a2
80009cac:	0692                	slli	a3,a3,0x4
80009cae:	8f0d                	sub	a4,a4,a1
80009cb0:	00d617b3          	sll	a5,a2,a3
80009cb4:	0187d593          	srli	a1,a5,0x18
80009cb8:	0015b593          	seqz	a1,a1
80009cbc:	058e                	slli	a1,a1,0x3
80009cbe:	00b797b3          	sll	a5,a5,a1
80009cc2:	8dd5                	or	a1,a1,a3
80009cc4:	01c7d693          	srli	a3,a5,0x1c
80009cc8:	0016b693          	seqz	a3,a3
80009ccc:	068a                	slli	a3,a3,0x2
80009cce:	00d797b3          	sll	a5,a5,a3
80009cd2:	8dd5                	or	a1,a1,a3
80009cd4:	01e7d693          	srli	a3,a5,0x1e
80009cd8:	0016b693          	seqz	a3,a3
80009cdc:	0686                	slli	a3,a3,0x1
80009cde:	00d797b3          	sll	a5,a5,a3
80009ce2:	8dd5                	or	a1,a1,a3
80009ce4:	fff7c693          	not	a3,a5
80009ce8:	82fd                	srli	a3,a3,0x1f
80009cea:	8dd5                	or	a1,a1,a3
80009cec:	00b71733          	sll	a4,a4,a1
80009cf0:	01f5c793          	xori	a5,a1,31
80009cf4:	00b51333          	sll	t1,a0,a1
80009cf8:	00b61633          	sll	a2,a2,a1
80009cfc:	00f2d5b3          	srl	a1,t0,a5
80009d00:	00167693          	andi	a3,a2,1
80009d04:	00b65793          	srli	a5,a2,0xb
80009d08:	01665513          	srli	a0,a2,0x16
80009d0c:	0506                	slli	a0,a0,0x1
80009d0e:	9542                	add	a0,a0,a6
80009d10:	c0055503          	lhu	a0,-1024(a0)
80009d14:	00165813          	srli	a6,a2,0x1
80009d18:	00b762b3          	or	t0,a4,a1
80009d1c:	0785                	addi	a5,a5,1
80009d1e:	02a50733          	mul	a4,a0,a0
80009d22:	02f73733          	mulhu	a4,a4,a5
80009d26:	87b2                	mv	a5,a2
80009d28:	9836                	add	a6,a6,a3
80009d2a:	40d006b3          	neg	a3,a3
80009d2e:	0512                	slli	a0,a0,0x4
80009d30:	fff74713          	not	a4,a4
80009d34:	953a                	add	a0,a0,a4
80009d36:	00155713          	srli	a4,a0,0x1
80009d3a:	8ef9                	and	a3,a3,a4
80009d3c:	8732                	mv	a4,a2
80009d3e:	030505b3          	mul	a1,a0,a6
80009d42:	8e8d                	sub	a3,a3,a1
80009d44:	00f51593          	slli	a1,a0,0xf
80009d48:	02d53533          	mulhu	a0,a0,a3
80009d4c:	8105                	srli	a0,a0,0x1
80009d4e:	952e                	add	a0,a0,a1
80009d50:	02c505b3          	mul	a1,a0,a2
80009d54:	02c536b3          	mulhu	a3,a0,a2
80009d58:	97ae                	add	a5,a5,a1
80009d5a:	00b7b5b3          	sltu	a1,a5,a1
80009d5e:	972e                	add	a4,a4,a1
80009d60:	9736                	add	a4,a4,a3
80009d62:	8d19                	sub	a0,a0,a4
80009d64:	025535b3          	mulhu	a1,a0,t0
80009d68:	02550533          	mul	a0,a0,t0
80009d6c:	00a307b3          	add	a5,t1,a0
80009d70:	0067b533          	sltu	a0,a5,t1
80009d74:	9596                	add	a1,a1,t0
80009d76:	952e                	add	a0,a0,a1
80009d78:	00150713          	addi	a4,a0,1
80009d7c:	02c705b3          	mul	a1,a4,a2
80009d80:	40b305b3          	sub	a1,t1,a1
80009d84:	00b7b6b3          	sltu	a3,a5,a1
80009d88:	40d006b3          	neg	a3,a3
80009d8c:	8ef1                	and	a3,a3,a2
80009d8e:	96ae                	add	a3,a3,a1
80009d90:	00b7e363          	bltu	a5,a1,80009d96 <__udivdi3+0x3d4>
80009d94:	853a                	mv	a0,a4
80009d96:	00c6b5b3          	sltu	a1,a3,a2
80009d9a:	0015c693          	xori	a3,a1,1
80009d9e:	96aa                	add	a3,a3,a0
80009da0:	8746                	mv	a4,a7
80009da2:	b5e5                	j	80009c8a <__udivdi3+0x2c8>
80009da4:	01065793          	srli	a5,a2,0x10
80009da8:	02c5d733          	divu	a4,a1,a2
80009dac:	8edd                	or	a3,a3,a5
80009dae:	02c707b3          	mul	a5,a4,a2
80009db2:	8d9d                	sub	a1,a1,a5
80009db4:	e6a9                	bnez	a3,80009dfe <__udivdi3+0x43c>
80009db6:	01055693          	srli	a3,a0,0x10
80009dba:	05c2                	slli	a1,a1,0x10
80009dbc:	0542                	slli	a0,a0,0x10
80009dbe:	8dd5                	or	a1,a1,a3
80009dc0:	8141                	srli	a0,a0,0x10
80009dc2:	02c5d5b3          	divu	a1,a1,a2
80009dc6:	02c587b3          	mul	a5,a1,a2
80009dca:	8e9d                	sub	a3,a3,a5
80009dcc:	06c2                	slli	a3,a3,0x10
80009dce:	8d55                	or	a0,a0,a3
80009dd0:	02c556b3          	divu	a3,a0,a2
80009dd4:	05c2                	slli	a1,a1,0x10
80009dd6:	96ae                	add	a3,a3,a1
80009dd8:	00b6b533          	sltu	a0,a3,a1
80009ddc:	972a                	add	a4,a4,a0
80009dde:	b575                	j	80009c8a <__udivdi3+0x2c8>
80009de0:	468d                	li	a3,3
80009de2:	06d60d63          	beq	a2,a3,80009e5c <__udivdi3+0x49a>
80009de6:	4681                	li	a3,0
80009de8:	4791                	li	a5,4
80009dea:	4701                	li	a4,0
80009dec:	e8f61fe3          	bne	a2,a5,80009c8a <__udivdi3+0x2c8>
80009df0:	8109                	srli	a0,a0,0x2
80009df2:	01e59693          	slli	a3,a1,0x1e
80009df6:	8ec9                	or	a3,a3,a0
80009df8:	0025d713          	srli	a4,a1,0x2
80009dfc:	b579                	j	80009c8a <__udivdi3+0x2c8>
80009dfe:	01855813          	srli	a6,a0,0x18
80009e02:	05a2                	slli	a1,a1,0x8
80009e04:	00851793          	slli	a5,a0,0x8
80009e08:	01051693          	slli	a3,a0,0x10
80009e0c:	0ff57893          	zext.b	a7,a0
80009e10:	0105e5b3          	or	a1,a1,a6
80009e14:	83e1                	srli	a5,a5,0x18
80009e16:	0186d813          	srli	a6,a3,0x18
80009e1a:	02c5d533          	divu	a0,a1,a2
80009e1e:	02c506b3          	mul	a3,a0,a2
80009e22:	0562                	slli	a0,a0,0x18
80009e24:	8d95                	sub	a1,a1,a3
80009e26:	05a2                	slli	a1,a1,0x8
80009e28:	8ddd                	or	a1,a1,a5
80009e2a:	02c5d6b3          	divu	a3,a1,a2
80009e2e:	02c687b3          	mul	a5,a3,a2
80009e32:	06c2                	slli	a3,a3,0x10
80009e34:	8d9d                	sub	a1,a1,a5
80009e36:	9536                	add	a0,a0,a3
80009e38:	05a2                	slli	a1,a1,0x8
80009e3a:	0105e5b3          	or	a1,a1,a6
80009e3e:	02c5d6b3          	divu	a3,a1,a2
80009e42:	02c687b3          	mul	a5,a3,a2
80009e46:	06a2                	slli	a3,a3,0x8
80009e48:	8d9d                	sub	a1,a1,a5
80009e4a:	05a2                	slli	a1,a1,0x8
80009e4c:	0115e5b3          	or	a1,a1,a7
80009e50:	02c5d5b3          	divu	a1,a1,a2
80009e54:	9536                	add	a0,a0,a3
80009e56:	00b506b3          	add	a3,a0,a1
80009e5a:	bd05                	j	80009c8a <__udivdi3+0x2c8>
80009e5c:	555555b7          	lui	a1,0x55555
80009e60:	55558593          	addi	a1,a1,1365 # 55555555 <_extram_size+0x53555555>
80009e64:	02a5b633          	mulhu	a2,a1,a0
80009e68:	02a58533          	mul	a0,a1,a0
80009e6c:	02e5b6b3          	mulhu	a3,a1,a4
80009e70:	02e585b3          	mul	a1,a1,a4
80009e74:	962e                	add	a2,a2,a1
80009e76:	00b635b3          	sltu	a1,a2,a1
80009e7a:	9532                	add	a0,a0,a2
80009e7c:	95b6                	add	a1,a1,a3
80009e7e:	00c536b3          	sltu	a3,a0,a2
80009e82:	96ae                	add	a3,a3,a1
80009e84:	00d60733          	add	a4,a2,a3
80009e88:	9536                	add	a0,a0,a3
80009e8a:	00c73633          	sltu	a2,a4,a2
80009e8e:	00d536b3          	sltu	a3,a0,a3
80009e92:	0505                	addi	a0,a0,1
80009e94:	95b2                	add	a1,a1,a2
80009e96:	00d70633          	add	a2,a4,a3
80009e9a:	00153693          	seqz	a3,a0
80009e9e:	00e63533          	sltu	a0,a2,a4
80009ea2:	96b2                	add	a3,a3,a2
80009ea4:	952e                	add	a0,a0,a1
80009ea6:	00c6b733          	sltu	a4,a3,a2
80009eaa:	972a                	add	a4,a4,a0
80009eac:	bbf9                	j	80009c8a <__udivdi3+0x2c8>

Disassembly of section .text.libc.memset:

8000a2ae <memset>:
8000a2ae:	872a                	mv	a4,a0
8000a2b0:	c22d                	beqz	a2,8000a312 <.Lmemset_memset_end>

8000a2b2 <.Lmemset_unaligned_byte_set_loop>:
8000a2b2:	01e51693          	slli	a3,a0,0x1e
8000a2b6:	c699                	beqz	a3,8000a2c4 <.Lmemset_fast_set>
8000a2b8:	00b50023          	sb	a1,0(a0)
8000a2bc:	0505                	addi	a0,a0,1
8000a2be:	167d                	addi	a2,a2,-1 # ff7fffff <__AHB_SRAM_segment_end__+0xf5f7fff>
8000a2c0:	fa6d                	bnez	a2,8000a2b2 <.Lmemset_unaligned_byte_set_loop>
8000a2c2:	a881                	j	8000a312 <.Lmemset_memset_end>

8000a2c4 <.Lmemset_fast_set>:
8000a2c4:	0ff5f593          	zext.b	a1,a1
8000a2c8:	00859693          	slli	a3,a1,0x8
8000a2cc:	8dd5                	or	a1,a1,a3
8000a2ce:	01059693          	slli	a3,a1,0x10
8000a2d2:	8dd5                	or	a1,a1,a3
8000a2d4:	02000693          	li	a3,32
8000a2d8:	00d66f63          	bltu	a2,a3,8000a2f6 <.Lmemset_word_set>

8000a2dc <.Lmemset_fast_set_loop>:
8000a2dc:	c10c                	sw	a1,0(a0)
8000a2de:	c14c                	sw	a1,4(a0)
8000a2e0:	c50c                	sw	a1,8(a0)
8000a2e2:	c54c                	sw	a1,12(a0)
8000a2e4:	c90c                	sw	a1,16(a0)
8000a2e6:	c94c                	sw	a1,20(a0)
8000a2e8:	cd0c                	sw	a1,24(a0)
8000a2ea:	cd4c                	sw	a1,28(a0)
8000a2ec:	9536                	add	a0,a0,a3
8000a2ee:	8e15                	sub	a2,a2,a3
8000a2f0:	fed676e3          	bgeu	a2,a3,8000a2dc <.Lmemset_fast_set_loop>
8000a2f4:	ce19                	beqz	a2,8000a312 <.Lmemset_memset_end>

8000a2f6 <.Lmemset_word_set>:
8000a2f6:	4691                	li	a3,4
8000a2f8:	00d66863          	bltu	a2,a3,8000a308 <.Lmemset_byte_set_loop>

8000a2fc <.Lmemset_word_set_loop>:
8000a2fc:	c10c                	sw	a1,0(a0)
8000a2fe:	9536                	add	a0,a0,a3
8000a300:	8e15                	sub	a2,a2,a3
8000a302:	fed67de3          	bgeu	a2,a3,8000a2fc <.Lmemset_word_set_loop>
8000a306:	c611                	beqz	a2,8000a312 <.Lmemset_memset_end>

8000a308 <.Lmemset_byte_set_loop>:
8000a308:	00b50023          	sb	a1,0(a0)
8000a30c:	0505                	addi	a0,a0,1
8000a30e:	167d                	addi	a2,a2,-1
8000a310:	fe65                	bnez	a2,8000a308 <.Lmemset_byte_set_loop>

8000a312 <.Lmemset_memset_end>:
8000a312:	853a                	mv	a0,a4
8000a314:	8082                	ret

Disassembly of section .text.libc.strlen:

8000a316 <strlen>:
8000a316:	85aa                	mv	a1,a0
8000a318:	00357693          	andi	a3,a0,3
8000a31c:	c29d                	beqz	a3,8000a342 <.Lstrlen_aligned>
8000a31e:	00054603          	lbu	a2,0(a0)
8000a322:	ce21                	beqz	a2,8000a37a <.Lstrlen_done>
8000a324:	0505                	addi	a0,a0,1
8000a326:	00357693          	andi	a3,a0,3
8000a32a:	ce81                	beqz	a3,8000a342 <.Lstrlen_aligned>
8000a32c:	00054603          	lbu	a2,0(a0)
8000a330:	c629                	beqz	a2,8000a37a <.Lstrlen_done>
8000a332:	0505                	addi	a0,a0,1
8000a334:	00357693          	andi	a3,a0,3
8000a338:	c689                	beqz	a3,8000a342 <.Lstrlen_aligned>
8000a33a:	00054603          	lbu	a2,0(a0)
8000a33e:	ce15                	beqz	a2,8000a37a <.Lstrlen_done>
8000a340:	0505                	addi	a0,a0,1

8000a342 <.Lstrlen_aligned>:
8000a342:	01010637          	lui	a2,0x1010
8000a346:	10160613          	addi	a2,a2,257 # 1010101 <_flash_size+0x10101>
8000a34a:	00761693          	slli	a3,a2,0x7

8000a34e <.Lstrlen_wordstrlen>:
8000a34e:	4118                	lw	a4,0(a0)
8000a350:	0511                	addi	a0,a0,4
8000a352:	40c707b3          	sub	a5,a4,a2
8000a356:	fff74713          	not	a4,a4
8000a35a:	8ff9                	and	a5,a5,a4
8000a35c:	8ff5                	and	a5,a5,a3
8000a35e:	dbe5                	beqz	a5,8000a34e <.Lstrlen_wordstrlen>
8000a360:	1571                	addi	a0,a0,-4
8000a362:	01879713          	slli	a4,a5,0x18
8000a366:	eb11                	bnez	a4,8000a37a <.Lstrlen_done>
8000a368:	0505                	addi	a0,a0,1
8000a36a:	01079713          	slli	a4,a5,0x10
8000a36e:	e711                	bnez	a4,8000a37a <.Lstrlen_done>
8000a370:	0505                	addi	a0,a0,1
8000a372:	00879713          	slli	a4,a5,0x8
8000a376:	e311                	bnez	a4,8000a37a <.Lstrlen_done>
8000a378:	0505                	addi	a0,a0,1

8000a37a <.Lstrlen_done>:
8000a37a:	8d0d                	sub	a0,a0,a1
8000a37c:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_current_locale:

8000a37e <__SEGGER_RTL_current_locale>:
8000a37e:	00000537          	lui	a0,0x0
8000a382:	00450533          	add	a0,a0,tp
8000a386:	00052503          	lw	a0,0(a0) # 0 <__AHB_SRAM_segment_used_size__>
8000a38a:	e519                	bnez	a0,8000a398 <__SEGGER_RTL_current_locale+0x1a>
8000a38c:	00000537          	lui	a0,0x0
8000a390:	00450533          	add	a0,a0,tp
8000a394:	00450513          	addi	a0,a0,4 # 4 <__AHB_SRAM_segment_used_size__+0x4>
8000a398:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_mbtowc:

8000a39a <__SEGGER_RTL_ascii_mbtowc>:
8000a39a:	4701                	li	a4,0
8000a39c:	c19d                	beqz	a1,8000a3c2 <__SEGGER_RTL_ascii_mbtowc+0x28>
8000a39e:	c215                	beqz	a2,8000a3c2 <__SEGGER_RTL_ascii_mbtowc+0x28>
8000a3a0:	0005c603          	lbu	a2,0(a1)
8000a3a4:	01861593          	slli	a1,a2,0x18
8000a3a8:	0005cc63          	bltz	a1,8000a3c0 <__SEGGER_RTL_ascii_mbtowc+0x26>
8000a3ac:	85e1                	srai	a1,a1,0x18
8000a3ae:	c111                	beqz	a0,8000a3b2 <__SEGGER_RTL_ascii_mbtowc+0x18>
8000a3b0:	c110                	sw	a2,0(a0)
8000a3b2:	0006a023          	sw	zero,0(a3) # 800000 <__DLM_segment_end__+0x5c0000>
8000a3b6:	0006a223          	sw	zero,4(a3)
8000a3ba:	00b03733          	snez	a4,a1
8000a3be:	a011                	j	8000a3c2 <__SEGGER_RTL_ascii_mbtowc+0x28>
8000a3c0:	5779                	li	a4,-2
8000a3c2:	853a                	mv	a0,a4
8000a3c4:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_wctomb:

8000a3c6 <__SEGGER_RTL_ascii_wctomb>:
8000a3c6:	07f00613          	li	a2,127
8000a3ca:	00b67463          	bgeu	a2,a1,8000a3d2 <__SEGGER_RTL_ascii_wctomb+0xc>
8000a3ce:	5579                	li	a0,-2
8000a3d0:	8082                	ret
8000a3d2:	00b50023          	sb	a1,0(a0)
8000a3d6:	4505                	li	a0,1
8000a3d8:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_isctype:

8000a3da <__SEGGER_RTL_ascii_isctype>:
8000a3da:	07f00613          	li	a2,127
8000a3de:	02a66263          	bltu	a2,a0,8000a402 <__SEGGER_RTL_ascii_isctype+0x28>
8000a3e2:	8000a637          	lui	a2,0x8000a
8000a3e6:	59c60613          	addi	a2,a2,1436 # 8000a59c <__SEGGER_RTL_ascii_ctype_map>
8000a3ea:	9532                	add	a0,a0,a2
8000a3ec:	8000a637          	lui	a2,0x8000a
8000a3f0:	55160613          	addi	a2,a2,1361 # 8000a551 <__SEGGER_RTL_ascii_ctype_mask>
8000a3f4:	95b2                	add	a1,a1,a2
8000a3f6:	00054503          	lbu	a0,0(a0)
8000a3fa:	0005c583          	lbu	a1,0(a1)
8000a3fe:	8d6d                	and	a0,a0,a1
8000a400:	8082                	ret
8000a402:	4501                	li	a0,0
8000a404:	8082                	ret

Disassembly of section .text.libc.__SEGGER_RTL_ascii_iswctype:

8000a406 <__SEGGER_RTL_ascii_iswctype>:
8000a406:	07f00613          	li	a2,127
8000a40a:	02a66263          	bltu	a2,a0,8000a42e <__SEGGER_RTL_ascii_iswctype+0x28>
8000a40e:	8000a637          	lui	a2,0x8000a
8000a412:	59c60613          	addi	a2,a2,1436 # 8000a59c <__SEGGER_RTL_ascii_ctype_map>
8000a416:	9532                	add	a0,a0,a2
8000a418:	8000a637          	lui	a2,0x8000a
8000a41c:	55160613          	addi	a2,a2,1361 # 8000a551 <__SEGGER_RTL_ascii_ctype_mask>
8000a420:	95b2                	add	a1,a1,a2
8000a422:	00054503          	lbu	a0,0(a0)
8000a426:	0005c583          	lbu	a1,0(a1)
8000a42a:	8d6d                	and	a0,a0,a1
8000a42c:	8082                	ret
8000a42e:	4501                	li	a0,0
8000a430:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_zero:

8000b018 <__SEGGER_init_zero>:
8000b018:	4008                	lw	a0,0(s0)
8000b01a:	404c                	lw	a1,4(s0)
8000b01c:	0421                	addi	s0,s0,8
8000b01e:	c591                	beqz	a1,8000b02a <.L__SEGGER_init_zero_Done>

8000b020 <.L__SEGGER_init_zero_Loop>:
8000b020:	00050023          	sb	zero,0(a0)
8000b024:	0505                	addi	a0,a0,1
8000b026:	15fd                	addi	a1,a1,-1
8000b028:	fde5                	bnez	a1,8000b020 <.L__SEGGER_init_zero_Loop>

8000b02a <.L__SEGGER_init_zero_Done>:
8000b02a:	8082                	ret

Disassembly of section .segger.init.__SEGGER_init_copy:

8000b02c <__SEGGER_init_copy>:
8000b02c:	4008                	lw	a0,0(s0)
8000b02e:	404c                	lw	a1,4(s0)
8000b030:	4410                	lw	a2,8(s0)
8000b032:	0431                	addi	s0,s0,12
8000b034:	ca09                	beqz	a2,8000b046 <.L__SEGGER_init_copy_Done>

8000b036 <.L__SEGGER_init_copy_Loop>:
8000b036:	00058683          	lb	a3,0(a1)
8000b03a:	00d50023          	sb	a3,0(a0)
8000b03e:	0505                	addi	a0,a0,1
8000b040:	0585                	addi	a1,a1,1
8000b042:	167d                	addi	a2,a2,-1
8000b044:	fa6d                	bnez	a2,8000b036 <.L__SEGGER_init_copy_Loop>

8000b046 <.L__SEGGER_init_copy_Done>:
8000b046:	8082                	ret
