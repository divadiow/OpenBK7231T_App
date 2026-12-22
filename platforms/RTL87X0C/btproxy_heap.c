// Keep the SDK allocator intact. Its free list is private to this translation unit.
#include "../../sdk/OpenRTL87X0C/component/os/freertos/freertos_v10.0.1/Source/portable/MemMang/heap_5.c"

size_t Z2_LargestFreePayload(void)
{
	size_t largest = 0;
	vTaskSuspendAll();
	for(BlockLink_t* b = xStart.pxNextFreeBlock; b && b != pxEnd; b = b->pxNextFreeBlock)
	{
		if(b->xBlockSize > largest) largest = b->xBlockSize;
	}
	xTaskResumeAll();
	return largest > xHeapStructSize ? largest - xHeapStructSize : 0;
}
