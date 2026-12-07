#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#define _WINSOCK_DEPRECATED_NO_WARNINGS

#include <windows.h>
#include <winsock2.h>
#include <ws2bth.h>
#include <atomic>
#include <mutex>
#include <string>
#include <stdlib.h>
#include "../BluetoothException.h"
#include "../BTSerialPortBinding.h"
#include "BluetoothHelpers.h"

struct bluetooth_data
{
	SOCKET s;
	bool initialized;
	std::atomic<bool> closing{true};
	std::mutex readMutex;
};

using namespace std;

BTSerialPortBinding *BTSerialPortBinding::Create(string address, int channelID)
{
	if (channelID <= 0)
		throw BluetoothException("ChannelID should be a positive int value");

	auto obj = new BTSerialPortBinding(address, channelID);

	if (!obj->data->initialized)
	{
		delete obj;
		throw BluetoothException("Unable to initialize socket library");
	}

	return obj;
}

BTSerialPortBinding::BTSerialPortBinding(string address, int channelID)
	: address(address), channelID(channelID), data(new bluetooth_data())
{
	data->s = INVALID_SOCKET;
	data->initialized = BluetoothHelpers::Initialize();
}

BTSerialPortBinding::~BTSerialPortBinding()
{
	if (data->initialized)
		BluetoothHelpers::Finalize();
}

void BTSerialPortBinding::Connect()
{
	Close();

	int status = SOCKET_ERROR;

	data->s = socket(AF_BTH, SOCK_STREAM, BTHPROTO_RFCOMM);

	if (data->s != SOCKET_ERROR)
	{
		SOCKADDR_BTH addr = { 0 };
		int addrSize = sizeof(SOCKADDR_BTH);
		TCHAR addressBuffer[40];

		if (address.length() >= 40)
			throw BluetoothException("Address length is invalid");

		for (size_t i = 0; i < address.length(); i++)
			addressBuffer[i] = (TCHAR)address[i];

		addressBuffer[address.length()] = 0;

		status = WSAStringToAddress(addressBuffer, AF_BTH, nullptr, (LPSOCKADDR)&addr, &addrSize);

		if (status != SOCKET_ERROR)
		{
			addr.port = channelID;
			status = connect(data->s, (LPSOCKADDR)&addr, addrSize);

			if (status != SOCKET_ERROR)
			{
				unsigned long enableNonBlocking = 1;
				status = ioctlsocket(data->s, FIONBIO, &enableNonBlocking);
			}
		}
	}

	if (status != 0)
	{
		string message = BluetoothHelpers::GetWSAErrorMessage(WSAGetLastError());

		Close();

		throw BluetoothException("Cannot connect: " + message);
	}
	data->closing = false;
}

void BTSerialPortBinding::Close()
{
	data->closing = true;
	std::lock_guard<std::mutex> lock(data->readMutex);
	if (data->s != INVALID_SOCKET)
	{
		closesocket(data->s);
		data->s = INVALID_SOCKET;
	}
}

int BTSerialPortBinding::Read(char *buffer, int length)
{
	std::lock_guard<std::mutex> lock(data->readMutex);
	if (data->s == INVALID_SOCKET)
		throw BluetoothException("connection has been closed");

	if (buffer == nullptr)
		throw BluetoothException("buffer cannot be null");

	if (length == 0)
		return 0;

	while (!data->closing)
	{
		fd_set set;
		FD_ZERO(&set);
		FD_SET(data->s, &set);
		// Let Close stop the reader before releasing the socket.
		timeval timeout{0, 250000};
		const int ready = select(0, &set, nullptr, nullptr, &timeout);
		if (ready == SOCKET_ERROR)
			throw BluetoothException(BluetoothHelpers::GetWSAErrorMessage(WSAGetLastError()));
		if (ready == 0 || data->closing)
			continue;

		const int size = recv(data->s, buffer, length, 0);
		if (size >= 0)
			return size;
		const int error = WSAGetLastError();
		if (error != WSAEWOULDBLOCK && error != WSAEINTR)
			throw BluetoothException(BluetoothHelpers::GetWSAErrorMessage(error));
	}
	throw BluetoothException("connection has been closed");
}

void BTSerialPortBinding::Write(const char *buffer, int length)
{
	if (buffer == nullptr)
		throw BluetoothException("buffer cannot be null");

	if (length == 0)
		return;

	if (data->s == INVALID_SOCKET)
		throw BluetoothException("Attempting to write to a closed connection");

	if (send(data->s, buffer, length, 0) != length)
		throw BluetoothException("Writing attempt was unsuccessful");
}

bool BTSerialPortBinding::IsDataAvailable()
{
	if (data->s == INVALID_SOCKET)
		throw BluetoothException("connection has been closed");

	u_long count;
	ioctlsocket(data->s, FIONREAD, &count);
	return count > 0;
}

//void BTSerialPortBinding::SetTimeouts(int readTimeout, int writeTimeout)
//{
//	this->readTimeout = readTimeout;
//	this->writeTimeout = writeTimeout;
//}