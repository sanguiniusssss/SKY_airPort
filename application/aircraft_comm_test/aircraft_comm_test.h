#ifndef AIRCRAFT_COMM_TEST_H
#define AIRCRAFT_COMM_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AIRCRAFT_COMM_TEST
#define AIRCRAFT_COMM_TEST 1 /* 验证完成后改为 0 */
#endif

void AircraftCommTestInit(void);
void AircraftCommTestTask(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_COMM_TEST_H */
