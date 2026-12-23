// SPDX-License-Identifier: Apache-2.0
// Clean-room AIDL specification of ICitSensorService V1.

package vendor.xiaomi.sensor.citsensorservice;

@VintfStability
interface ICitSensorService {
    int initHallSocket(boolean enable);
    int getHallEvent();
    int calibrate(int sensorType, int mode);
    int channelCalibrate(int sensorType, int channel, float value);
    int getConfig(int sensorType, inout float[] data, int param1, int param2);
    int setConfig(int sensorType, int param, float value);
    int selftest(int sensorType, int mode);
    int collectData(int sensorType);
    int triggerCwbDump(int sensorType, int brightness, boolean force);
    void enableCitSensorServiceLog(boolean enable);
    String getCalibrated();
    int setBrightness(int brightness);
    int setArrayConfig(int sensorType, inout float[] data, int length);
    int getSensorSn(int sensorType, inout char[] sn);
    int getRegData(int sensorType);
    void misCheck();
}
