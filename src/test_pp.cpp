
#include <iostream>
#include <vector>
#include <string>
#include <getopt.h>
#include <time.h>

#include "minas_app.h"
#include "time_stamp.h"
#include <thread>
#include <chrono>

void timespecInc(struct timespec &tick, int nsec)
{
    tick.tv_nsec += nsec;
    while (tick.tv_nsec >= NSEC_PER_SECOND)
    {
        tick.tv_nsec -= NSEC_PER_SECOND;
        tick.tv_sec++;
    }
}

using namespace std;
int main(int argc, char *argv[])
{

  std::string ifname = "enp3s0";
  ethercat::EtherCatManager manager(ifname);

  vector<minas_control::MinasClient *> vecClient;
  vector<MinasHandle> hMinas;
  vector<bool> vecArriveFlag;
  vector<minas_control::MinasOutput> vecOutput;
  vector<minas_control::MinasInput> vecInput;

  vector<int32_t> vecInitialPos;

  for (uint8_t clientNo = 0; clientNo < manager.getNumClients(); clientNo++)
    {
        vecClient.push_back(new minas_control::MinasClient(manager, clientNo + 1));
        
        //-- change to MINAS driver ID
        hMinas.push_back(clientNo);

        //-- motor not arrive
        vecArriveFlag.push_back(FALSE);
    }

  //up is construct minas

  cout << "=========>> [Enter minasInit]" << endl;

    for (uint8_t clientNo = 0; clientNo < hMinas.size(); clientNo++)
    {
        minas_control::MinasClient *client = vecClient[clientNo];

        //-- clear error
        client->reset();

        //-- set paramete from PANATERM test program
        client->setTrqueForEmergencyStop(100);      // 100%
        client->setOverLoadLevel(50);               // 50%
        client->setOverSpeedLevel(1200);             // r/min
        client->setMotorWorkingRange(0.1);          // 0.1

        client->setInterpolationTimePeriod(4000);   // 4 msec

        //-- servo on
        client->servoOn();

        //-- get a initial position for motor action once
        minas_control::MinasInput input = client->readInputs();
        vecInput.push_back(input);


        vecInitialPos.push_back(vecInput[clientNo].position_actual_value);

        //-- set target position
        minas_control::MinasOutput output;
        memset(&output, 0x00, sizeof(minas_control::MinasOutput));
        vecOutput.push_back(output);

        //-- Position control
        //vecTargetPos.push_back(vecInitialPos[clientNo]);
    }

    cout << "=========>> [Leave minasInit]" << endl;

    std::cout<<"before sleep"<<std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(5));
    std::cout<<"end sleep"<<std::endl;

    //up is init OK

    //minasCtrl(vecInitialPos, hMinas, vecInput, vecOutput,vecClient,10);
    //minasCtrl(vecInitialPos, hMinas, vecInput, vecOutput,vecClient,-10);


    for (int i = 0; i <= 2000; i++ ) {
      for (std::vector<minas_control::MinasClient*>::iterator it = vecClient.begin(); it != vecClient.end(); ++it){
        minas_control::MinasClient* client = (*it);
        minas_control::MinasInput input = client->readInputs();
        minas_control::MinasOutput output = client->readOutputs();

        output.operation_mode = 0x08; // (csp) cyclic synchronous position mode

        if ( i % 10 == 0){
            printf("err = %04x, ctrl %04x, status %04x, op_mode = %2d, pos = %08x, vel = %08x, tor = %08x\n",
               input.error_code, output.controlword, input.statusword, input.operation_mode, input.position_actual_value, input.velocity_actual_value, input.torque_actual_value);
            if ( input.statusword & 0x0400 ) { // target reached (bit 10)
              printf("target reached\n");
              break;
            }
            //printf("Tick %8d.%09d\n", tick.tv_sec, tick.tv_nsec);
            printf("Input:\n");
            printf(" 603Fh %08x :Error code\n", input.error_code);
            printf(" 6041h %08x :Statusword\n", input.statusword);
            printf(" 6061h %08x :Modes of operation display\n", input.operation_mode);
            printf(" 6064h %08x :Position actual value\n", input.position_actual_value);
            printf(" 606Ch %08x :Velocity actual value\n", input.velocity_actual_value);
            printf(" 6077h %08x :Torque actual value\n", input.torque_actual_value);
            printf(" 60B9h %08x :Touch probe status\n", input.touch_probe_status);
            printf(" 60BAh %08x :Touch probe pos1 pos value\n", input.touch_probe_posl_pos_value);
            printf(" 60FDh %08x :Digital inputs\n", input.digital_inputs);
            printf("Output:\n");
            printf(" 6040h %08x :Controlword\n", output.controlword);
            printf(" 6060h %08x :Mode of operation\n", output.operation_mode);
            printf(" 6071h %08x :Target Torque\n", output.target_torque);
            printf(" 6072h %08x :Max Torque\n", output.max_torque);
            printf(" 607Ah %08x :Target Position\n", output.target_position);
            printf(" 6080h %08x :Max motor speed\n", output.max_motor_speed);
            printf(" 60B8h %08x :Touch Probe function\n", output.touch_probe_function);
            printf(" 60FFh %08x :Target Velocity\n", output.target_velocity);
            printf(" 60B0h %08x :Position Offset\n", output.position_offset);
          }
    
        //output.controlword   |= 0x0004; // enable new-set-point (bit4)
        // (csp) cyclic synchronous position mode
        
        //output.position_offset = 0x80000*sin(i/200.0);
        output.position_offset = 0x10000 * sin(i / 200.0);
        
        client->writeOutputs(output);
      } // for vecClient
    
      usleep(4*1000);
      //timespecInc(tick, period);
        // check overrun
      struct timespec before;
      clock_gettime(CLOCK_REALTIME, &before);
      //double overrun_time = (before.tv_sec + double(before.tv_nsec)/NSEC_PER_SECOND) -  (tick.tv_sec + double(tick.tv_nsec)/NSEC_PER_SECOND);
      //if (overrun_time > 0.0){
      //  fprintf(stderr, "  overrun: %f", overrun_time);
      //}
      //clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &tick, NULL);
    }

    
    cout << "=========>> [Enter minasFree]" << endl;

    for (vector<minas_control::MinasClient *>::iterator it = vecClient.begin(); it != vecClient.end(); ++it)
    {
        minas_control::MinasClient *client = (*it);
        
        minas_control::MinasInput input = client->readInputs();

        client->printPDSStatus(input);
        client->printPDSOperation(input);

        //-- servo off
        client->servoOff();
    }

    cout << "=========>> [Leave minasFree]" << endl;

  return 0;
}