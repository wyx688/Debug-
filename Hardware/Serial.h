#ifndef SERIAL_H
#define SERIAL_H

#define SERIAL_LINE_SIZE 32

void Serial_Init(void);
void Serial_Reset(void);
int Serial_ReadLine(char line[SERIAL_LINE_SIZE]);
void Serial_Write(const char *text);

#endif
