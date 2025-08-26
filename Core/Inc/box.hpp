#ifndef BOX_AUTO_HPP
#define BOX_AUTO_HPP

enum BoxAutoState {
    BOX_AUTO_START,
    BOX_AUTO_STEP2,
    BOX_AUTO_STEP3,
    BOX_AUTO_STEP4,
    BOX_IDLE,
    BOX_OPEN,
    BOX_ARM_DOWN,
    BOX_CLOSE,
    BOX_ARM_UP,
    BOX_DONE
};

void Receive_Ros_Command();
void setup_box();
void start_auto_collect_box();
int box_manual_control(int manual_command);
void collect_box();

int box_open();
int box_close();
int arm_down();
int arm_up();


#endif