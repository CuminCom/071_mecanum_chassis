#include "chassis_input.h"

#include <math.h>
#include <stdio.h>

static int FloatNear(float actual, float expected)
{
    return fabsf(actual - expected) < 0.0001f;
}

static int ExpectCommand(
    const char *name,
    ChassisInputCommand_t command,
    float vx,
    float vy,
    float omega)
{
    if ((FloatNear(command.vx, vx) == 0) ||
        (FloatNear(command.vy, vy) == 0) ||
        (FloatNear(command.omega, omega) == 0))
    {
        (void)fprintf(
            stderr,
            "%s: got (%.4f, %.4f, %.4f)\n",
            name,
            command.vx,
            command.vy,
            command.omega);
        return 0;
    }

    return 1;
}

int main(void)
{
    ChassisInputCommand_t command;
    ChassisInputStatus_e status;

    status = ChassisInput_Update(
        0, 0, 0, 1U, 0U, &command);
    if ((status != CHASSIS_INPUT_OK) ||
        (ExpectCommand("center", command, 0.0f, 0.0f, 0.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        784, -784, -784, 1U, 0U, &command);
    if ((status != CHASSIS_INPUT_OK) ||
        (ExpectCommand("full positive axes", command, 1.0f, 1.0f, 1.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        -784, 784, 784, 1U, 0U, &command);
    if ((status != CHASSIS_INPUT_OK) ||
        (ExpectCommand("full negative axes", command, -1.0f, -1.0f, -1.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        4, -4, 4, 1U, 0U, &command);
    if ((status != CHASSIS_INPUT_OK) ||
        (ExpectCommand("deadband", command, 0.0f, 0.0f, 0.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        2000, -2000, 2000, 1U, 0U, &command);
    if ((status != CHASSIS_INPUT_OK) ||
        (ExpectCommand("clamp", command, 1.0f, 1.0f, -1.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        784, -784, -784, 0U, 0U, &command);
    if ((status != CHASSIS_INPUT_REMOTE_OFFLINE) ||
        (ExpectCommand("offline", command, 0.0f, 0.0f, 0.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        784, -784, -784, 1U, 1U, &command);
    if ((status != CHASSIS_INPUT_REMOTE_FAILSAFE) ||
        (ExpectCommand("failsafe", command, 0.0f, 0.0f, 0.0f) == 0))
    {
        return 1;
    }

    status = ChassisInput_Update(
        0, 0, 0, 1U, 0U, 0);
    if (status != CHASSIS_INPUT_INVALID_ARGUMENT)
    {
        return 1;
    }

    (void)puts("All chassis input tests passed.");
    return 0;
}
