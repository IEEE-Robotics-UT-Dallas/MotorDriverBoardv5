/*
 * faults.h
 *
 * Fault and status bits reported in telemetry.
 *
 * FAULT_* bits are latched: motors stay off until the condition is gone AND
 * the faults are cleared (publish to /clear_faults, or swap the battery).
 * STATUS_* bits just describe the current state.
 */

#ifndef INC_FAULTS_H_
#define INC_FAULTS_H_

/* Latched faults: any of these disables all motor outputs. */
#define FAULT_BATT_UNDERVOLTAGE     (1u << 0)
#define FAULT_BATT_CRITICAL         (1u << 1)
#define FAULT_BATT_OVERVOLTAGE      (1u << 2)
#define FAULT_ADC_STALE             (1u << 3)

#define FAULT_LATCHED_MASK          (0x00FFu)

/* Status (not latched). */
#define STATUS_MOTORS_ENABLED       (1u << 8)
#define STATUS_BATT_ABSENT          (1u << 9)
#define STATUS_BATT_LOW             (1u << 10)
#define STATUS_CMD_VEL_TIMEOUT      (1u << 11)
#define STATUS_DRV_NFAULT           (1u << 12)  /* drive DRV nFAULT pin asserted     */
#define STATUS_ACC_NFAULT           (1u << 13)  /* accessory DRV nFAULT asserted     */
#define STATUS_IMU_OK               (1u << 14)
#define STATUS_CURRENT_LIMITING     (1u << 15)  /* soft current limit is scaling output */

#endif /* INC_FAULTS_H_ */
