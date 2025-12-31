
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

        client->printPDSStatus(input);
        client->printPDSOperation(input);
    }
    
    cout << "=========>> [Leave minasInit]" << endl;
   
    std::cout<<"before sleep"<<std::endl;
    //std::this_thread::sleep_for(std::chrono::seconds(3));
    std::cout<<"end sleep"<<std::endl;

    //up is init OK

    vector<int32_t> vecBasePos;   // CSP base position per axis
    vector<bool>    vecCspReady;  // CSP init flag per axis

    vecBasePos.resize(hMinas.size());
    vecCspReady.resize(hMinas.size(), false);
    struct timespec tick;
    for (uint8_t i = 0; i < hMinas.size(); i++) {

        minas_control::MinasClient* client = vecClient[i];
        minas_control::MinasOutput& output = vecOutput[i];
        minas_control::MinasInput  input;

        // 切 CSP（只做一次）
        output.operation_mode = 0x08;
        client->writeOutputs(output);

        // 等 CSP mode ready
        do {
            input = client->readInputs();
        } while (input.operation_mode != 0x08);

        // 鎖定 base position
        vecBasePos[i] = input.position_actual_value;
        vecCspReady[i] = true;

        client->servoOn();
        
        //client->readSDOLog();
    }

    std::cout<<"before sleep in set csp"<<std::endl;
    //std::this_thread::sleep_for(std::chrono::seconds(3));
    std::cout<<"end sleep in set csp"<<std::endl;

    const long period_ns = 4000 * 1000; // 4ms
    const int period_us = 4000; // 4ms
  
    //clock_gettime(CLOCK_MONOTONIC, &tick);

    for(int t=0;t<250;t++){
      for (uint8_t i = 0; i < hMinas.size(); i++) {
        minas_control::MinasClient* client = vecClient[i];
        minas_control::MinasOutput& output = vecOutput[i];
        auto input = client->readInputs();
        client->set_limit();
        output.operation_mode = 0x08;
        output.controlword = 0x0F;
        output.target_position = input.position_actual_value;  // ★讓誤差=0
        vecBasePos[i] = input.position_actual_value;
        client->writeOutputs(output);
        std::this_thread::sleep_for(std::chrono::microseconds(4000));

      }
      
    }

    for (int k = 0; k < 2000; k++) {

        for (uint8_t i = 0; i < hMinas.size(); i++) {

            if (!vecCspReady[i]) continue;

            minas_control::MinasClient* client = vecClient[i];
            minas_control::MinasOutput& output = vecOutput[i];

            output.operation_mode = 0x08;
            output.controlword    = 0x0F;
            //output.target_position = vecBasePos[i]; // 先保持不動  OK
            
            //vecBasePos[i] = vecBasePos[i] + 10;
            //output.target_position = vecBasePos[i];
            output.target_position = vecBasePos[i] + (int32_t)(10000 * sin(2.0 * M_PI * k / 1000.0));
            std::cout<<"aa"<<std::endl;
            
            client->writeOutputs(output);

            auto input = client->readInputs();

            client->readSDOLog();
          //std::cout << "act=" << input.position_actual_value
          //<< " tgt=" << output.target_position << "\n";
        }

        std::this_thread::sleep_for(std::chrono::microseconds(period_us));
    }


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