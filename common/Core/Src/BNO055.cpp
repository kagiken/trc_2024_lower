#include "BNO055.hpp"

typedef struct Values{
    int16_t rawx, rawy, rawz;
    float x, y, z;
}Values;

typedef struct Angles{
    int16_t rawroll, rawpitch, rawyaw;
    float roll, pitch, yaw;
}Angles;

typedef struct Quaternion{
    int16_t raww, rawx, rawy, rawz;
    double w, x, y, z;
    float roll, pitch, yaw;
}Quaternion;

typedef struct Chip{
    uint8_t id;
    uint8_t accel;
    uint8_t gyro;
    uint8_t mag;
    uint8_t sw[2];
    uint8_t bootload;
    uint8_t serial[16];
}Chip;

/* �O���[�o���ϐ� */
static Values accel = {0};
static Values gyro = {0};
static Values mag = {0};
static Values lia = {0};
static Values gravity = {0};
static Angles euler = {0};
static Quaternion quat = {0};
static int temperature = 0;

/* static�t���ϐ� */
static uint8_t calib;
static uint8_t calibration[22];
static Chip ID;
static uint8_t rx, tx[2];  //I2C variables
static uint8_t rawdata[22]; //Temporary array for input data values
static uint8_t op_mode;
static uint8_t pwr_mode;
static float accel_scale, rate_scale, angle_scale;
static int temp_scale;

/* static�t���֐��̃v���g�^�C�v�錾 */
static void BNO055_Readchar(uint8_t location);
static void BNO055_Writechar(uint8_t location, uint8_t value);
static void BNO055_Set_Page(uint8_t value);
static uint8_t BNO055_Check(void);
/* static�t��get�֐��̃v���g�^�C�v�錾 */
static void BNO055_Set_Mode(uint8_t omode);
static void BNO055_Get_Accel(void);
static void BNO055_Get_Gyro(void);
static void BNO055_Get_Mag(void);
static void BNO055_Get_Lia(void);
static void BNO055_Get_Grv(void);
static void BNO055_Get_Quat(void);
static void BNO055_Get_Angles(void);
static void BNO055_Get_Temp(void);
static void BNO055_Get_Calib(void);

void BNO055_Init(void)
{
	BNO055_Reset();

    accel_scale = 0.001f;
    rate_scale = 1.0f/16.0f;
    angle_scale = 1.0f/16.0f;
    temp_scale = 1;

	if(BNO055_Check()){
		while(1){
			HAL_GPIO_TogglePin(LED7_GPIO_Port,LED7_Pin);
			HAL_Delay(50);
		}
	}

}

void BNO055_Reset(void)
{
     BNO055_Readchar(BNO055_SYS_TRIGGER_ADDR);
    rx = rx | 0x20;
    BNO055_Writechar(BNO055_SYS_TRIGGER_ADDR,rx);
      //Wait for the system to come back up again (datasheet says 650ms)
    HAL_Delay(675);

    // if (HAL_GetTick() < 680) {
	// 	BNO055_Readchar(BNO055_SYS_TRIGGER_ADDR);
	//     rx = rx | 0x20;
	// 	BNO055_Writechar(BNO055_SYS_TRIGGER_ADDR,rx);
	// 	BNO055_Writechar(BNO055_OPR_MODE_ADDR,OPERATION_MODE_NDOF);
	// 	op_mode = OPERATION_MODE_NDOF;
	// }
    // else if(HAL_GetTick() < 1360){
	// 	BNO055_Writechar(BNO055_OPR_MODE_ADDR,OPERATION_MODE_NDOF);
	// 	op_mode = OPERATION_MODE_NDOF;
	// }
}

static void BNO055_Readchar(uint8_t location)
{
    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, location, I2C_MEMADD_SIZE_8BIT, &rx, 1, 10);
}

static void BNO055_Writechar(uint8_t location, uint8_t value)
{
    tx[0] = value;
    HAL_I2C_Mem_Write(&USE_BNO055_I2C, BNO055_ADDRESS, location, I2C_MEMADD_SIZE_8BIT, tx, 1, 10);
}

static void BNO055_Set_Page(uint8_t value)
{
	BNO055_Writechar(BNO055_PAGE_ID_ADDR,value);
}

static uint8_t BNO055_Check(void)
{
    //Check we have communication link with the chip
    BNO055_Readchar(BNO055_CHIP_ID_ADDR);

    if (rx != 0xA0){
    	return 1;
    }

    //Grab the chip ID and software versions
    tx[0] = BNO055_CHIP_ID_ADDR;

    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_CHIP_ID_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 7, 10);

    ID.id = rawdata[0];
    ID.accel = rawdata[1];
    ID.mag = rawdata[2];
    ID.gyro = rawdata[3];
    ID.sw[0] = rawdata[4];
    ID.sw[1] = rawdata[5];
    ID.bootload = rawdata[6];

    BNO055_Set_Page(1);

    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_UNIQUE_ID_ADDR, I2C_MEMADD_SIZE_8BIT, ID.serial, 16, 10);

    BNO055_Set_Page(0);

    return 0;
}

void BNO055_Set_ExternalCrystal(int yn)
{
	// Read the current status from the device
    BNO055_Readchar(BNO055_SYS_TRIGGER_ADDR);

    if(yn){
    	rx = rx | 0x80;
    }else{
    	rx = rx & 0x7F;
    }

    BNO055_Writechar(BNO055_SYS_TRIGGER_ADDR,rx);
}

void BNO055_Set_Accel_Units(uint8_t units)
{
    BNO055_Readchar(BNO055_UNIT_SEL_ADDR);

    if(units == MPERSPERS){
        rx = rx & 0xFE;
        accel_scale = 0.01f;
    }else{
        rx = rx | units;
        accel_scale = 0.001f;
    }

    BNO055_Writechar(BNO055_UNIT_SEL_ADDR,rx);
}

void BNO055_Set_Anglerate_Units(uint8_t units)
{
    BNO055_Readchar(BNO055_UNIT_SEL_ADDR);

    if(units == DEG_PER_SEC){
        rx = rx & 0xFD;
        rate_scale = 1.0f/16.0f;
    }else{
        rx = rx | units;
        rate_scale = 1.0f/900.0f;
    }

    BNO055_Writechar(BNO055_UNIT_SEL_ADDR,rx);
}

void BNO055_Set_Angle_Units(uint8_t units)
{
    BNO055_Readchar(BNO055_UNIT_SEL_ADDR);

    if(units == DEGREES){
        rx = rx & 0xFB;
        angle_scale = 1.0f/16.0f;
    }else{
        rx = rx | units;
        rate_scale = 1.0f/900.0f;
    }

    BNO055_Writechar(BNO055_UNIT_SEL_ADDR,rx);
}

void BNO055_Set_Temp_Units(uint8_t units)
{
    BNO055_Readchar(BNO055_UNIT_SEL_ADDR);

    if(units == CENTIGRADE){
        rx = rx & 0xEF;
        temp_scale = 1;
    }else{
        rx = rx | units;
        temp_scale = 2;
    }

    BNO055_Writechar(BNO055_UNIT_SEL_ADDR,rx);
}

void BNO055_Set_Orientation(uint8_t units)
{
    BNO055_Readchar(BNO055_UNIT_SEL_ADDR);

    if(units == WINDOWS){
    	rx = rx &0x7F;
    }else{
    	rx = rx | units;
    }

    BNO055_Writechar(BNO055_UNIT_SEL_ADDR,rx);
}

static void BNO055_Set_Mode(uint8_t omode)
{
    BNO055_Writechar(BNO055_OPR_MODE_ADDR,omode);
    op_mode = omode;
}

void BNO055_Set_Powermode(uint8_t pmode)
{
    BNO055_Writechar(BNO055_PWR_MODE_ADDR,pmode);
    pwr_mode = pmode;
}

void BNO055_Update_Data(void)
{
	BNO055_Set_Mode(OPERATION_MODE_NDOF);
	// BNO055_Get_Calib();
	// BNO055_Get_Accel();
	// BNO055_Get_Gyro();
	// BNO055_Get_Mag();
	// BNO055_Get_Lia();
	// BNO055_Get_Grv();
	// BNO055_Get_Quat();
	BNO055_Get_Angles();
	// BNO055_Get_Temp();
}

static void BNO055_Get_Accel(void)
{
    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_ACCEL_DATA_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 6, 10);

    accel.rawx = (rawdata[1] << 8 | rawdata[0]);
    accel.rawy = (rawdata[3] << 8 | rawdata[2]);
    accel.rawz = (rawdata[5] << 8 | rawdata[4]);

    accel.x = (float)(accel.rawx)*accel_scale;
    accel.y = (float)(accel.rawy)*accel_scale;
    accel.z = (float)(accel.rawz)*accel_scale;
}

static void BNO055_Get_Gyro(void)
{
    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_GYRO_DATA_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 6, 10);

    gyro.rawx = (rawdata[1] << 8 | rawdata[0]);
    gyro.rawy = (rawdata[3] << 8 | rawdata[2]);
    gyro.rawz = (rawdata[5] << 8 | rawdata[4]);

    gyro.x = (float)(gyro.rawx)*rate_scale;
    gyro.y = (float)(gyro.rawy)*rate_scale;
    gyro.z = (float)(gyro.rawz)*rate_scale;
}

static void BNO055_Get_Mag(void)
{
    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_MAG_DATA_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 6, 10);

    mag.rawx = (rawdata[1] << 8 | rawdata[0]);
    mag.rawy = (rawdata[3] << 8 | rawdata[2]);
    mag.rawz = (rawdata[5] << 8 | rawdata[4]);
    mag.x = (float)(mag.rawx);
    mag.y = (float)(mag.rawy);
    mag.z = (float)(mag.rawz);
}

static void BNO055_Get_Lia(void)
{
    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 6, 10);

    lia.rawx = (rawdata[1] << 8 | rawdata[0]);
    lia.rawy = (rawdata[3] << 8 | rawdata[2]);
    lia.rawz = (rawdata[5] << 8 | rawdata[4]);

    lia.x = (float)(lia.rawx)*accel_scale;
    lia.y = (float)(lia.rawy)*accel_scale;
    lia.z = (float)(lia.rawz)*accel_scale;
}

static void BNO055_Get_Grv(void)
{
	HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_GRAVITY_DATA_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 6, 10);

	gravity.rawx = (rawdata[1] << 8 | rawdata[0]);
    gravity.rawy = (rawdata[3] << 8 | rawdata[2]);
    gravity.rawz = (rawdata[5] << 8 | rawdata[4]);

    gravity.x = (float)(gravity.rawx)*accel_scale;
    gravity.y = (float)(gravity.rawy)*accel_scale;
    gravity.z = (float)(gravity.rawz)*accel_scale;
}

static void BNO055_Get_Quat(void)
{
    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_QUATERNION_DATA_W_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 8, 10);

    quat.raww = (rawdata[1] << 8 | rawdata[0]);
    quat.rawx = (rawdata[3] << 8 | rawdata[2]);
    quat.rawy = (rawdata[5] << 8 | rawdata[4]);
    quat.rawz = (rawdata[7] << 8 | rawdata[6]);

    quat.w = (double)(quat.raww)/16384.0f;
    quat.x = (double)(quat.rawx)/16384.0f;
    quat.y = (double)(quat.rawy)/16384.0f;
    quat.z = (double)(quat.rawz)/16384.0f;

    double ysqr = quat.y * quat.y;

    // roll (x-axis rotation)
    double t0 = +2.0 * (quat.w * quat.x + quat.y * quat.z);
    double t1 = +1.0 - 2.0 * (quat.x * quat.x + ysqr);
    quat.roll = atan2(t0, t1);

    // pitch (y-axis rotation)
    double t2 = +2.0 * (quat.w * quat.y - quat.z * quat.x);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    quat.pitch = asin(t2);

    // yaw (z-axis rotation)
    double t3 = +2.0 * (quat.w * quat.z + quat.x * quat.y);
    double t4 = +1.0 - 2.0 * (ysqr + quat.z * quat.z);
    quat.yaw = atan2(t3, t4);
}

static void BNO055_Get_Angles(void)
{
	HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, BNO055_EULER_H_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 6, 10);

    euler.rawyaw = (rawdata[1] << 8 | rawdata[0]);
    euler.rawroll = (rawdata[3] << 8 | rawdata[2]);
    euler.rawpitch = (rawdata[5] << 8 | rawdata[4]);

    euler.yaw = 360.0 - (float)(euler.rawyaw)*angle_scale;
    euler.roll = (float)(euler.rawroll)*angle_scale;
    euler.pitch = (float)(euler.rawpitch)*angle_scale;
}

static void BNO055_Get_Temp(void)
{
    BNO055_Readchar(BNO055_TEMP_ADDR);
    temperature = rx / temp_scale;
}

static void BNO055_Get_Calib(void)
{
     BNO055_Readchar(BNO055_CALIB_STAT_ADDR);
     calib = rx;
}

void BNO055_Read_Calibration_Data(void)
{
    uint8_t tempmode = op_mode;

    BNO055_Set_Mode(OPERATION_MODE_CONFIG);
    HAL_Delay(20);

    HAL_I2C_Mem_Read(&USE_BNO055_I2C, BNO055_ADDRESS, ACCEL_OFFSET_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, rawdata, 22, 10);

    BNO055_Set_Mode(tempmode);
    HAL_Delay(10);
}

void BNO055_Write_Calibration_Data(void)
{
    uint8_t tempmode = op_mode;

    BNO055_Set_Mode(OPERATION_MODE_CONFIG);
    HAL_Delay(20);

    HAL_I2C_Mem_Write(&USE_BNO055_I2C, BNO055_ADDRESS, ACCEL_OFFSET_X_LSB_ADDR, I2C_MEMADD_SIZE_8BIT, calibration, 22, 10);

    BNO055_Set_Mode(tempmode);
    HAL_Delay(10);
}

void BNO055_Set_Mapping(uint8_t orient)
{
    switch (orient){
        case 0:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x21);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x04);
            break;
        case 1:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x24);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x00);
            break;
        case 2:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x24);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x00);
            break;
        case 3:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x21);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x02);
            break;
        case 4:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x24);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x03);
            break;
        case 5:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x21);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x01);
            break;
        case 6:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x21);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x07);
            break;
        case 7:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x24);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x05);
            break;
        default:
            BNO055_Writechar(BNO055_AXIS_MAP_CONFIG_ADDR,0x24);
            BNO055_Writechar(BNO055_AXIS_MAP_SIGN_ADDR,0x00);
        }
}

float BNO055_Get_Accel_x(void)
{
	return accel.x;
}

float BNO055_Get_Accel_y(void)
{
	return accel.y;
}

float BNO055_Get_Accel_z(void)
{
	return accel.z;
}

float BNO055_Get_Gyro_x(void)
{
	return gyro.x;
}

float BNO055_Get_Gyro_y(void)
{
	return gyro.y;
}

float BNO055_Get_Gyro_z(void)
{
	return -gyro.z;
}

float BNO055_Get_Mag_x(void)
{
	return mag.x;
}

float BNO055_Get_Mag_y(void)
{
	return mag.y;
}

float BNO055_Get_Mag_z(void)
{
	return mag.z;
}

float BNO055_Get_Lia_x(void)
{
	return lia.x;
}

float BNO055_Get_Lia_y(void)
{
	return lia.y;
}

float BNO055_Get_Lia_z(void)
{
	return lia.z;
}

float BNO055_Get_Gravity_x(void)
{
	return gravity.x;
}

float BNO055_Get_Gravity_y(void)
{
	return gravity.y;
}

float BNO055_Get_Gravity_z(void)
{
	return gravity.z;
}

float BNO055_Get_Euler_Roll(void)
{
	return euler.roll;
}

float BNO055_Get_Euler_Pitch(void)
{
	return euler.pitch;
}

float BNO055_Get_Euler_Yaw(void)
{
	return euler.yaw;
}

float BNO055_Get_Quat_Roll(void)
{
	return quat.roll;
}

float BNO055_Get_Quat_Pitch(void)
{
	return quat.pitch;
}

float BNO055_Get_Quat_Yaw(void)
{
	return quat.yaw;
}

float BNO055_Get_Temperature(void)
{
	return temperature;
}
