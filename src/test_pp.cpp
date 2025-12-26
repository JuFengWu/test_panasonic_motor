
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
/*

void minasConfig(vector<minas_control::MinasInput> vecInput, vector<minas_control::MinasOutput> &vecOutput, vector<minas_control::MinasClient *> &vecClient, MinasHandle _handle, uint32_t _pos, 
                                                    uint32_t _vel, uint32_t _acc, uint32_t _dec)
{
    cout << "=========>> [Enter minasConfig]" << endl;

    minas_control::MinasClient *client = vecClient[_handle];

    //-- Position control
    vecOutput[_handle].target_position = _pos;
    
    vecOutput[_handle].max_motor_speed = 1140;   // rad/min
    vecOutput[_handle].target_torque = 5000;     // 0% (unit 0.1%)
    vecOutput[_handle].max_torque = 5000;        // 50% (unit 0.1%)
    vecOutput[_handle].operation_mode = 0x01;   // position profile mode (pp)
    vecOutput[_handle].controlword = 0x001f;    // move to operation enabled + new set-point (bit4) + change set immediately (bit5)
    
    //-- set profile velocity
    client->setProfileVelocity(_vel);

    //-- set profile acceleration
    client->setProfileAcceleration(_acc);

    //-- set profile deceleration
    client->setProfileDeceleration(_dec);

    //-- pp control model setup
    //-- see controlword(6040.h) p.107 & statusword(6041.h) p.113
    client->writeOutputs(vecOutput[_handle]);
    while (!(vecInput[_handle].statusword & 0x1000))
    {
        vecInput[_handle] = client->readInputs(); // bit12 (set-point acknowledge)
    }
    

    vecOutput[_handle].controlword &= ~0x0010; // clear new set-point (bit4)
    client->writeOutputs(vecOutput[_handle]);
    while (vecInput[_handle].statusword & 0x0400)
    {
        vecInput[_handle] = client->readInputs(); // bit12 (set-point acknowledge)
    }


    cout << "Target position has been changed to: "<< hex << vecOutput[_handle].target_position << endl;

    cout << "=========>> [Leave minasConfig]" << endl;
}
void minasUnitCtrl(vector<int32_t> &vecInitialPos, vector<MinasHandle> &hMinas, vector<minas_control::MinasInput> &vecInput, vector<minas_control::MinasOutput> &vecOutput, vector<minas_control::MinasClient *> &vecClient,MinasHandle _handle, double _round, uint32_t _cycle)
{
    minas_control::MinasClient *client = vecClient[_handle];
    vecInput[_handle] = client->readInputs();
    vecOutput[_handle] = client->readOutputs();

    //-- Judge if it is reached
    if (_cycle % 10 == 0)
    {

        //-- Target reached 
        //-- see statusword (6041h) p.102
        if (vecInput[_handle].statusword & 0x0400)
        {
            vecInitialPos[_handle] = vecInput[_handle].position_actual_value;

            //-- target reached (bit 10)
            cout << "Target reached, current position is: " << hex << vecInitialPos[_handle] << endl;

            vecArriveFlag[_handle] = TRUE;

            return;
        }
    }

    client->writeOutputs(vecOutput[_handle]);
}

void minasCtrl(vector<int32_t> &vecInitialPos, vector<MinasHandle> &hMinas, vector<minas_control::MinasInput> &vecInput, vector<minas_control::MinasOutput> &vecOutput, vector<minas_control::MinasClient *> &vecClient, double _round)
{
    cout << "=========>> [Enter minasCtrl]" << endl;

    for (uint8_t clientNo = 0; clientNo < hMinas.size(); clientNo++)
    {
        cout << "  <<<  client no.  " << dec << clientNo << endl;
        minas_control::MinasClient *client = vecClient[clientNo];

        vecInput[clientNo] = client->readInputs();
        vecInitialPos[clientNo] = vecInput[clientNo].position_actual_value;

        cout << "  <<<  initial position   " << vecInitialPos[clientNo] << endl;

        vecTargetPos[clientNo] = vecInitialPos[clientNo] + 0x800000 * _round;

        //-- config new action
        minasConfig(vecInput, vecOutput, vecClient, clientNo, vecTargetPos[clientNo], 0x16000000, 0x80000000, 0x80000000);
    }
    
    //-- initialize time stamp
    timeStamp.timeStampInit();

    for (uint32_t cycle = 0;; cycle++)
    {
        //-- for several clients
        for (uint8_t clientNo = 0; clientNo < hMinas.size(); clientNo++)
        {
            minasUnitCtrl(vecInitialPos, hMinas, vecInput, vecOutput, vecClient, hMinas[clientNo], _round, cycle);
        }

        timeStamp.timeStampSync();

        bool allArriveFlag = TRUE;
        for (uint8_t clientNo = 0; clientNo < vecArriveFlag.size(); clientNo++)
        {
            allArriveFlag &= vecArriveFlag[clientNo];
        }
        
        if (allArriveFlag == TRUE)
        {
            for (uint8_t clientNo = 0; clientNo < hMinas.size(); clientNo++)
            {
                vecArriveFlag[clientNo] = FALSE;
            }

            break;
        }
    }

    cout << "=========>> [Leave minasCtrl]" << endl;
}
*/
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