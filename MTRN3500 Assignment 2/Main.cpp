#include "TMM.h"

int main(void) {
	ThreadManagement^ telUGV = gcnew ThreadManagement();

	telUGV->start();

	Console::WriteLine("Program finished. Press any key to continue...");
	Console::ReadKey();
	return 0;
}