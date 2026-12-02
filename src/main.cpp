#include <Arduino.h>
#include "logging_subsystem.h"
#include "logging_interface.h"
#include "SensorHealth.h"
#include "Barometer.h"
#include "Gps.h"
#include "ImuK.h"
#include "Pito.h"

#ifndef CALL_GPS
#define CALL_GPS 10
#endif
#ifndef CALL_PITOT
#define CALL_PITOT 50
#endif

class Periodic
{
public:
    explicit Periodic(uint32_t hz) : period_us_(1000000UL / hz) {}
    bool due()
    {
        if (t_ < period_us_)
            return false;
        t_ -= period_us_;
        if (t_ >= period_us_)
            t_ = 0;
        return true;
    }

private:
    uint32_t period_us_;
    elapsedMicros t_;
};

static Periodic imu_tick(CALL_IMU);
static Periodic baro_tick(CALL_BARO);
static Periodic gps_tick(CALL_GPS);
static Periodic pitot_tick(CALL_PITOT);

static sensors::Barometer baro_logger;
static sensors::ImuK imu_logger;
static sensors::Gps gps_logger;
static sensors::Pito pitot_logger;
static sensors::SensorHealth health_logger;

static bool logging_ok = false;
static uint32_t write_errors = 0;
static elapsedMillis status_timer, blink_timer;

static bool read_imu(sensors::ImuData &d)
{
    d = imu_logger.get();
    return imu_logger.isFresh();
}
static bool read_baro(sensors::BaroData &d)
{
    d = baro_logger.get();
    return baro_logger.isFresh();
}
static bool read_gps(sensors::GpsData &d)
{
    d = gps_logger.get();
    return gps_logger.isFresh();
}
static bool read_pitot(sensors::PitoData &d)
{
    d = pitot_logger.get();
    return pitot_logger.isFresh();
}

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    pinMode(LED_BUILTIN, OUTPUT);
    
    logging_ok = initialize_sd();
    if (!logging_ok)
    Serial.println("[ERROR] Logging disabled: SD init failed. Continuing without logging.");
    else
    {
        // Record the trust thresholds once at the start of every run.
        sensors::sensor_trust_limits limits = {3, 10, 5, 20}; // TODO real values
        health_logger = sensors::SensorHealth(limits);
        health_logger.loggable(SENSOR, SUB_SENSOR_TRUST, &limits);
    }
}

void loop()
{
    sensors::ImuData imu;
    bool hasImu = false;
    sensors::BaroData baro;
    bool hasBaro = false;
    sensors::GpsData gps;
    bool hasGPS = false;
    sensors::PitoData pitot;
    bool hasPitot = false;
    if (read_imu(imu) && logging_ok) {
        imu_logger.loggable(SENSOR, SUB_IMU, &imu);
        hasImu = true;
    }
    if (read_baro(baro) && logging_ok) {
        baro_logger.loggable(SENSOR, SUB_BARO, &baro);
        hasBaro = true;
    }
    if (read_gps(gps) && logging_ok) {
        gps_logger.loggable(SENSOR, SUB_GPS, &gps);
        hasGPS = true;
    }
    if (read_pitot(pitot) && logging_ok) {
        pitot_logger.loggable(SENSOR, SUB_PITOT, &pitot);
        hasPitot = true;
    }

    if (logging_ok && !write_to_sd())
        write_errors++;

    if (Serial.available() && Serial.read() == 'q')
    {
        logging_close();
        logging_ok = false;
        Serial.println("Log closed. Safe to remove the SD card.");
    }

    if (status_timer >= 5000)
    {
        status_timer = 0;
        Serial.printf("log: %s dropped=%lu write_errors=%lu\n", logging_ok ? "ON" : "OFF",
                      (unsigned long)logging_dropped(), (unsigned long)write_errors);
        if(hasBaro) {
           Serial.printf("baroTemp=%f baroPres=%f\n", baro.temp_C, baro.pressure_Pa);
        } else {Serial.printf("Baro no tick\n");}
        if(hasGPS) {
            Serial.printf("gpsLat=%lf gpsLong=%lf gpsAlt=%f gpsGrSpd=%f gpsNVel=%f gpsEVel=%f gpsDVel=%f\n",
                gps.latitude, gps.longitude, gps.altitude, gps.gr_speed, gps.n_vel, gps.e_vel, gps.d_vel);
        } else {Serial.printf("GPS no tick\n");}
        if(hasImu) {
             Serial.printf("imuAccelX=%f imuAccelY=%f imuAccelZ=%f imuGyroX=%f imuGyroY=%f imuGyroZ=%f imuMagX=%f imuMagY=%f imuMagZ=%f\n", 
                imu.accelX, imu.accelY, imu.accelZ, imu.gyroX, imu.gyroY, imu.gyroZ, imu.magX, imu.magY, imu.magZ);
        } else {Serial.printf("Imu no tick\n");}
        if(hasPitot) {
            Serial.printf("pitotTemp=%f pitotPres=%f\n", pitot.die_temp_C, pitot.pressure_Pa);
        } else {Serial.printf("Pitot no tick\n");}
    }

    if (blink_timer >= (logging_ok ? 500u : 100u))
    {
        blink_timer = 0;
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
}