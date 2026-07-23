#include "rtapi.h"			/* RTAPI realtime OS API */
#include "rtapi_app.h"		/* RTAPI realtime module decls */
#include "hal.h"			/* HAL public API decls */

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <float.h>
#include <string.h>

#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>

static char* MODULE_NAME = "rpstep_driver";
static char* MODULE_PREFIX = "rpstep";

// global packet counter
static uint32_t global_seq =0;

MODULE_AUTHOR("Infnorm");
MODULE_DESCRIPTION("Driver for rpstep");;
MODULE_LICENSE("GPL v2");

#define MAX_STEPGEN (4)
#define MAX_OUTPUTS (4)
#define MAX_INPUTS (4)

// Static assert: outputs use bits 0-30, reset uses bit 31
//static_assert(MAX_OUTPUTS <= 31, "MAX_OUTPUTS must be <= 31 to leave bit 31 for reset");
//static_assert(MAX_INPUTS <= 32, "MAX_INPUTS must be <= 32 for inputs bitfield");

// ##############################################################################################
// DATA STRUCTURES
// ##############################################################################################
typedef enum {
    MODE_POSITION, MODE_VELOCITY
} Mode;

typedef struct {
    hal_float_t steps_per_unit; // steps / units
    hal_float_t velocity_max; // unit / sec
    hal_float_t accel_max; // unit / sec^2

    hal_bit_t* stepper_enable;
    hal_float_t* position_cmd; // units
    hal_float_t* velocity_cmd; // units / sec
    hal_float_t* position_feedback; // steps
    hal_s32_t* frequency; // steps
    hal_float_t* position_gain;
    hal_float_t* ff1_gain;
    hal_float_t* deadband;
    Mode mode;

    float frequency_steps_per_second;
    float old_position_cmd;
    float old_steps_per_unit;
} Stepper;

typedef struct {
    hal_bit_t* status;
    Stepper steppers[MAX_STEPGEN];
    hal_bit_t* inputs[MAX_INPUTS];
    hal_bit_t* outputs[MAX_OUTPUTS];
    hal_bit_t* reset;  // Reset signal - maps to high bit of outputs
    hal_bit_t* estop;  // Estop state - set when RESPONSE_ESTOP received
} Data;

static Data* data;
static int hal_component_id;


int rp2040_max_frequency = 2000000; // we can do 2 MHz easy
//RTAPI_MP_INT(PRU_base_freq, "PRU base thread frequency");

static void rt_update_frequencies(void* arg, long period);
static void rt_recv(void* arg, long period);
static void rt_send(void* arg, long period);
static int rt_try_recv(Data* data, void* buf, int size);
static int udp_init();

// ##############################################################################################
// HAL INITIALIZATION AND DEINITIALIZATION
// ##############################################################################################
#define CHECK_RETVAL(MSG) \
    if(ret < 0) { \
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: ERROR: " #MSG, MODULE_NAME); \
        hal_exit(hal_component_id); \
        return -1; \
    }
int rtapi_app_main(void)
{
    rtapi_print_msg(RTAPI_MSG_ERR, "Compiled on " __DATE__ " " __TIME__ "\n");
    rtapi_print_msg(RTAPI_MSG_ERR, "starting rpstep BOO...");
    if((hal_component_id = hal_init(MODULE_NAME)) < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s ERROR: hal_init() failed \n", MODULE_NAME);
        return -1;
    }

    rtapi_print_msg(RTAPI_MSG_ERR, "starting malloc...");
    data = (Data*)hal_malloc(sizeof(Data));
    if(data == NULL) {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s ERROR: hal_malloc() failed \n", MODULE_NAME);
        hal_exit(hal_component_id);
        return -1;
    }

    rtapi_print_msg(RTAPI_MSG_ERR, "init network...");
    // Initialize network
    if(udp_init() < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "Error; UDP failed to initialize\n");
        return -1;
    }

    // Initialize all stepper parameters!
    int ret;

    ret = hal_pin_bit_newf(HAL_OUT, &data->status, hal_component_id, "%s.status", MODULE_PREFIX);
    CHECK_RETVAL("register status pin");
    *data->status = 0;

    rtapi_print_msg(RTAPI_MSG_ERR, "alloc steppers...");
    for(int i=0; i<MAX_STEPGEN; i++) {
        Stepper* stepper = &(data->steppers[i]);
        #define REGISTER_PIN(FUNC, direction, var, name, DEFAULT) \
            ret = FUNC(direction, &(var), hal_component_id, \
                "%s.stepgen.%d.%s", MODULE_PREFIX, i, name); \
            CHECK_RETVAL("pin/param export failed"); \
            *(var) = DEFAULT;
        #define REGISTER_PARAM(FUNC, direction, var, name, DEFAULT) \
            ret = FUNC(direction, &(var), hal_component_id, \
                "%s.stepgen.%d.%s", MODULE_PREFIX, i, name); \
            CHECK_RETVAL("pin/param export failed"); \
            (var) = DEFAULT;
             
        REGISTER_PARAM(hal_param_float_newf, HAL_RW, stepper->steps_per_unit, "steps-per-unit", 1.0)
        REGISTER_PARAM(hal_param_float_newf, HAL_RW, stepper->velocity_max, "velocity-max", 0.0)
        REGISTER_PARAM(hal_param_float_newf, HAL_RW, stepper->accel_max, "accel-max", 0.0)
        REGISTER_PIN(hal_pin_bit_newf, HAL_IN, stepper->stepper_enable, "enable", 1)
        REGISTER_PIN(hal_pin_float_newf, HAL_IN, stepper->position_cmd, "position-cmd", 0.0)
        REGISTER_PIN(hal_pin_float_newf, HAL_IN, stepper->velocity_cmd, "velocity-cmd", 0.0)
        REGISTER_PIN(hal_pin_float_newf, HAL_OUT, stepper->position_feedback, "position-feedback", 0.0)
        REGISTER_PIN(hal_pin_s32_newf, HAL_OUT, stepper->frequency, "frequency", 0.0)
        REGISTER_PIN(hal_pin_float_newf, HAL_IN, stepper->position_gain, "position-gain", 1.0) // TODO right?
        REGISTER_PIN(hal_pin_float_newf, HAL_IN, stepper->ff1_gain, "ff1-gain", 0.0) // TODO right?
        REGISTER_PIN(hal_pin_float_newf, HAL_IN, stepper->deadband, "deadband", 0.0) // TODO right?

        // Initialize state variables
        stepper->frequency_steps_per_second = 0.0f;
        stepper->old_position_cmd = 0.0f;
        stepper->old_steps_per_unit = 1.0f;  // Initialize to match default steps-per-unit
    }
    rtapi_print_msg(RTAPI_MSG_ERR, "init inputs...");
    for(int i=0;i<MAX_INPUTS;i++) {
        ret = hal_pin_bit_newf(HAL_OUT, &data->inputs[i], hal_component_id, "%s.input.%d", MODULE_PREFIX, i);
        *(data->inputs[i]) = 0;
        CHECK_RETVAL("register inputs");
    }
    rtapi_print_msg(RTAPI_MSG_ERR, "init outputs...");
    for(int i=0;i<MAX_OUTPUTS;i++) {
        ret = hal_pin_bit_newf(HAL_IN, &data->outputs[i], hal_component_id, "%s.output.%d", MODULE_PREFIX, i);
        *(data->outputs[i]) = 0;
        CHECK_RETVAL("register outputs");
    }
    ret = hal_pin_bit_newf(HAL_IN, &data->reset, hal_component_id, "%s.reset", MODULE_PREFIX);
    *data->reset = 0;
    CHECK_RETVAL("register reset pin");
    ret = hal_pin_bit_newf(HAL_OUT, &data->estop, hal_component_id, "%s.estop", MODULE_PREFIX);
    *data->estop = 0;
    CHECK_RETVAL("register estop pin");
    #undef REGISTER_PIN
    #undef REGISTER_PARAM



    rtapi_print_msg(RTAPI_MSG_ERR, "reg funcs...");
    char name[1024];
    #define EXPORT_FUNC(FUNC, HAS_FLOAT) \
        snprintf(name, sizeof(name), "%s.%s", MODULE_PREFIX, #FUNC); \
        ret = hal_export_funct(name, FUNC, data, HAS_FLOAT, 0, hal_component_id); \
        CHECK_RETVAL("register function"); 
    EXPORT_FUNC(rt_update_frequencies, 1);
    EXPORT_FUNC(rt_send, 0);
    EXPORT_FUNC(rt_recv, 1);

	rtapi_print_msg(RTAPI_MSG_ERR, "%s: initialization complete.\n", MODULE_NAME);
    hal_ready(hal_component_id);
}

static struct sockaddr_in dest_addr = {0};
static struct sockaddr_in src_addr = {0};
static int udp_socket;

int udp_init() {
    int ret;
    udp_socket = socket(PF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if(udp_socket < 0) {
        rtapi_print("ERROR: cannot open socket %s\n", strerror(errno));
        return -errno;
    }

    // initialize sockets
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(5000);
    dest_addr.sin_addr.s_addr = inet_addr("10.10.10.11");
    //dest_addr.sin_addr.s_addr = inet_addr("10.10.10.11");

    src_addr.sin_family = AF_INET;
    src_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    src_addr.sin_port = htons(10010);

    ret = bind(udp_socket, (struct sockaddr*)&src_addr, sizeof(src_addr));
    if(ret < 0) {
        rtapi_print("ERROR: bind: %s\n", strerror(errno));
        return -errno;
    }

    ret = connect(udp_socket, &dest_addr, sizeof(dest_addr));
    if(ret < 0) {
        rtapi_print("ERROR: connect: %s\n", strerror(errno));
        return -errno;
    }

    // Set timeouts to  10 us
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 10;
    ret = setsockopt(udp_socket, SOL_SOCKET, SO_RCVTIMEO, (char*)&timeout, sizeof(timeout));
    if(ret < 0) {
        rtapi_print("ERROR: setsockopt recv: %s\n", strerror(errno));
        return -errno;
    }
    ret = setsockopt(udp_socket, SOL_SOCKET, SO_SNDTIMEO, (char*)&timeout, sizeof(timeout));
    if(ret < 0) {
        rtapi_print("ERROR: setsockopt send: %s\n", strerror(errno));
        return -errno;
    }

    return 0;
}

typedef enum {
    CMD_REQUEST_SEND=0xfa0001fa,
    CMD_REQUEST_RECV=0xfa0002fa,
} PacketCmd;

typedef enum {
    RESPONSE_DATA=0xaf0001af,
    RESPONSE_ACK=0xaf0002af,
    RESPONSE_ESTOP=0xaf0003af,
} ResponseCode;

typedef struct  {
    int32_t cmd; // PacketCmd
    uint32_t seq;
    int32_t frequency[MAX_STEPGEN];
    uint32_t outputs;
} SendPacketRequest;

typedef struct {
    int32_t response; // ResponseCode
} SendPacketResponse;

typedef struct {
    int32_t cmd; // PacketCmd
    uint32_t seq;
} RecvPacketRequest;

typedef struct {
    int32_t response; // ResponseCode
    int32_t position_feedback[MAX_STEPGEN];
    uint32_t inputs;
} RecvPacketResponse;

void rt_send(void* data_, long period) {
    Data* data = (Data*)data_;
    // Fill packet
    SendPacketResponse response;
    // Pack data
    SendPacketRequest req;
    req.cmd = CMD_REQUEST_SEND;
    req.seq = global_seq++;
    req.outputs = 0;
    // Outputs are bitpacked
    for(int i=0;i<MAX_OUTPUTS;i++) {
        int out = *data->outputs[i] ;
        if(out)
            req.outputs |= (1<<i);
    }
    // Reset signal maps to high bit (bit 31)
    if( *data->reset) {
        req.outputs |= (1<<31);
    }
    // Stepgen just copied
    for(int i=0;i<MAX_STEPGEN;i++) {
        req.frequency[i] = (int32_t) data->steppers[i].frequency_steps_per_second;
    }
    // Send packet
    send(udp_socket, &req, sizeof(req), 0);
    
    int ret = rt_try_recv(data, &response, sizeof(response));
    if(ret == 0) {
        switch(response.response) {
            case RESPONSE_DATA:
            case RESPONSE_ACK:
                *data->estop = 0;  // Clear estop on successful communication
                break;
            case RESPONSE_ESTOP:
                rtapi_print_msg(RTAPI_MSG_ERR, "Received estop from %s", MODULE_NAME);
                *data->estop = 1;
                *data->status = 0;
                break;
            default:
                *data->status = 0;
                break;
        }
    }
}

static void install_data(Data* data, RecvPacketResponse* response) {
    *data->status = 1;
    for(int i = 0; i < MAX_STEPGEN; i++) {
        float old_feedback = *data->steppers[i].position_feedback;
        float new_feedback = (float)(response->position_feedback[i]) / data->steppers[i].steps_per_unit;
        if(fabs(new_feedback - old_feedback) > 0.5) {
            rtapi_print("big diff %f to %f\n", old_feedback, new_feedback);
        }
        *data->steppers[i].position_feedback = new_feedback;
    }
    for(int i = 0; i < MAX_INPUTS; i++) {
        *data->inputs[i] = (response->inputs & (1<<i)) != 0;
    }
}


void rt_recv(void* data_, long period) {
    Data* data = (Data*)data_;
    RecvPacketRequest req;
    RecvPacketResponse response;
    req.cmd = CMD_REQUEST_RECV;
    req.seq = global_seq++;
    send(udp_socket, (void*)&req, sizeof(req), 0);
    int ret = rt_try_recv(data, &response, sizeof(response));
    if(ret == 0) {
        switch(response.response) {
            case RESPONSE_DATA:
                install_data(data, &response);
            case RESPONSE_ACK:
                *data->estop = 0;  // Clear estop on successful communication
                break;
            case RESPONSE_ESTOP:
            	rtapi_print_msg(RTAPI_MSG_ERR, "Received estop from %s", MODULE_NAME);
                *data->estop = 1;
                *data->status = 0;
                break;
            default:
                *data->status = 0;
                break;
        }
    }
}

int rt_try_recv(Data* data, void* buf, int size) {
    static int accumulated_errors = 0;
    long long t1 = rtapi_get_time(), t2;
    int ret;
    do {
        ret = recv(udp_socket, buf, size, 0);
        if(ret < 0) rtapi_delay(10000); // 10000 ns
        t2 = rtapi_get_time();
    } while((ret < 0) && ((t2-t1) < 200*1000*1000)); 
    accumulated_errors = ret > 0 ? 0 : accumulated_errors + 1;
    if(accumulated_errors > 2) {
        rtapi_print("UDP communication failing: %s\n", strerror(errno));
        *data->status = 0;
        return -1;
    }
    return 0;
}

void rtapi_app_exit(void)
{
    int ret = shutdown(udp_socket, SHUT_RDWR);
    if (ret < 0)
        rtapi_print("ERROR: close socket: %s\n", strerror(errno));

    hal_exit(hal_component_id);
}



// ##############################################################################################
// RT FUNCTIONS
// ##############################################################################################
#define RTSTEP_MIN(x,y) \
    ((x) < (y) ? (x) : (y))
#define RTSTEP_ENSURE_NONZERO(x, DEFAULT) \
    ((x) != 0. ? (x) : (DEFAULT) )
#define RTSTEP_CLAMP(x, minval, maxval) \
    (x) < (minval) ? (minval) : (x) > (maxval) ? (maxval) : (x);

void rt_update_frequencies(void* arg_raw_, long period_ns) {
    Data * data = (Data*)arg_raw_;
    int i;
    float max_frequency;
    float max_acceleration;

    float dt = period_ns * 1e-9; // dt in seconds
    float one_over_dt = 1./dt;

    for(int i = 0; i < MAX_STEPGEN; i++) {
        Stepper* stepper = &data->steppers[i];

        // Check enable pin - if disabled, force frequency to 0
        if(!*stepper->stepper_enable) {
            stepper->frequency_steps_per_second = 0.0f;
            (*stepper->frequency) = 0;
            continue;
        }

        // Check for steps per unit changing
        if(stepper->steps_per_unit != stepper->old_steps_per_unit) {
            stepper->old_steps_per_unit = stepper->steps_per_unit;
            if(stepper->steps_per_unit == 0.) stepper->steps_per_unit = 1.;
        }
        // Handle velocity max
        float user_max_frequency = stepper->velocity_max > 0 ? stepper->velocity_max * fabs(stepper->steps_per_unit) : FLT_MAX;
        float max_frequency = RTSTEP_MIN(user_max_frequency, rp2040_max_frequency);
        float user_max_accel = stepper->accel_max > 0 ? stepper->accel_max * fabs(stepper->steps_per_unit) : FLT_MAX;
        float max_acceleration = RTSTEP_MIN(user_max_accel, max_frequency * one_over_dt);


        if(stepper->mode == MODE_POSITION) {
            float p_gain = RTSTEP_ENSURE_NONZERO(*stepper->position_gain, 1.0);
            float ff1_gain = RTSTEP_ENSURE_NONZERO(*stepper->ff1_gain, 1.0);
            float deadband = RTSTEP_ENSURE_NONZERO(*stepper->deadband, 1./fabs(stepper->old_steps_per_unit));

            float target_position = *stepper->position_cmd;
            float position_feedback = *stepper->position_feedback;
            float position_error = target_position - position_feedback;
            position_error = position_error > deadband ? position_error - deadband 
                           : position_error < -deadband ? position_error + deadband : 0.f;  
            
            
            float command_derivative = (target_position - stepper->old_position_cmd) * one_over_dt; // !!!
            stepper->old_position_cmd = target_position;
            //float exact_velocity = position_error * one_over_dt;
            float target_velocity = p_gain * position_error + ff1_gain * command_derivative;
            // NEW?! Should we do this 
            //if(fabs(exact_velocity) < fabs(target_velocity)) target_velocity = exact_velocity;
            //target_velocity = exact_velocity;
            float velocity_in_steps = target_velocity * stepper->steps_per_unit;
            // Clamp to the max frequency (taking into account velocity in steps can be positive or neg)
            velocity_in_steps = RTSTEP_CLAMP(velocity_in_steps, -max_frequency, max_frequency);

            // Clamp to min and max velocities allowed from current velocity
            float dv = max_acceleration * dt;
            velocity_in_steps = RTSTEP_CLAMP(velocity_in_steps, stepper->frequency_steps_per_second - dv, stepper->frequency_steps_per_second + dv);
            stepper->frequency_steps_per_second = velocity_in_steps;
            (*stepper->frequency) = (int32_t)velocity_in_steps;
        }       
    }
}

