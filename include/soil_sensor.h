#ifndef SOIL_SENSOR_H
#define SOIL_SENSOR_H

void  soil_sensor_init(void);
int   soil_sensor_read_raw(void);               /* raw ADC value */
float soil_sensor_read_moisture_pct(void);      /* averaged, calibrated 0..100 */
void  soil_sensor_set_calibration(int raw_dry, int raw_wet);
void send_moisture_reading(void);
void send_moisture_reading(Print &out = Serial);

#endif


//This is a test to try and add something to the Git n' stuff

//this is test 2