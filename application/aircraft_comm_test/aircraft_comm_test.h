#ifndef AIRCRAFT_COMM_TEST_H
#define AIRCRAFT_COMM_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AIRCRAFT_COMM_TEST
#define AIRCRAFT_COMM_TEST 0 /* 已接入 airport_cmd, 测试应用关闭 */
#endif

void AircraftCommTestInit(void);
void AircraftCommTestTask(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_COMM_TEST_H */
