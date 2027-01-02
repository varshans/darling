// SPDX-License-Identifier: GPL-3.0-only
// Copyright (C) 2027 Lubos Dolezel
// A menu with more items than fit on the screen stays below the menu bar and scrolls while the pointer is at its end, so that every item
// can be chosen (Inside Macintosh: Macintosh Toolbox Essentials, Menu Manager). The virtual top and bottom of GetMenuTrackingData are
// those of the whole menu. On the classic screen; the input is mouse events in the program's own queue. i386 only (the classic screen is
// 32-bit). Needs a window system.
#include <Carbon/Carbon.h>
#include <dlfcn.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#pragma clang diagnostic ignored "-Wdeprecated-declarations"

#ifdef __LP64__
int main(void)
{
	printf("SKIP classic_screen_menu_scrolling (the classic screen is 32-bit)\n");
	return 77;
}
#else

enum { kWidth = 512, kHeight = 342, kItems = 300, kMenu = 200, kX = 60 };

static int g_failures;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); g_failures++; } } while (0)

// The gesture, a step for every firing of the timer
enum Gesture { kToTheEnd, kBackToTheTop, kKeys, kOneItem, kReleaseOnArrow };
static enum Gesture g_gesture;
static int g_step;
static SInt32 g_top;                // the virtual top when the menu opened

static void mouse(UInt32 kind, double y)
{
	EventRef event = NULL;
	HIPoint at = { kX, y };
	EventMouseButton button = kEventMouseButtonPrimary;

	CreateEvent(NULL, kEventClassMouse, kind, GetCurrentEventTime(), kEventAttributeNone, &event);
	SetEventParameter(event, kEventParamMouseLocation, typeHIPoint, sizeof(at), &at);
	SetEventParameter(event, kEventParamMouseButton, typeMouseButton, sizeof(button), &button);
	PostEventToQueue(GetMainEventQueue(), event, kEventPriorityStandard);
	ReleaseEvent(event);
}

static void key(UInt32 code)
{
	EventRef event = NULL;
	UInt32 modifiers = 0;

	CreateEvent(NULL, kEventClassKeyboard, kEventRawKeyDown, GetCurrentEventTime(), kEventAttributeNone, &event);
	SetEventParameter(event, kEventParamKeyCode, typeUInt32, sizeof(code), &code);
	SetEventParameter(event, kEventParamKeyModifiers, typeUInt32, sizeof(modifiers), &modifiers);
	PostEventToQueue(GetMainEventQueue(), event, kEventPriorityStandard);
	ReleaseEvent(event);
}

static bool black(int x, int y)
{
	PixMapHandle map = (*GetMainDevice())->gdPMap;
	const unsigned char* row = (const unsigned char*) GetPixBaseAddr(map) + (long) y * GetPixRowBytes(map);

	return (row[x / 8] >> (7 - x % 8)) & 1;
}

static int blackIn(int left, int top, int right, int bottom)
{
	int count = 0;

	for (int y = top; y < bottom; y++)
		for (int x = left; x < right; x++)
			count += black(x, y);
	return count;
}

static pascal void step(EventLoopTimerRef timer, void* data)
{
	MenuTrackingData now;

	if (GetMenuTrackingData(NULL, &now) != noErr)
		return;
	g_step++;
	if (g_step == 1)
	{
		g_top = now.virtualMenuTop;
		CHECK(g_top >= GetMBarHeight() - 1, "the menu begins at %d, over the menu bar", (int) g_top);
		CHECK(now.virtualMenuBottom - g_top >= kItems * 16, "the whole menu is %d high", (int) (now.virtualMenuBottom - g_top));
		// the arrow: between the last lines of the screen, a triangle of 6 rows, 11 to 1 pixels
		int arrow = blackIn(42, kHeight - 20, 75, kHeight - 4);
		CHECK(arrow == 36, "%d black pixels in the place of the arrow", arrow);
		// (the click on the title left the button down)
		if (g_gesture != kKeys)
			mouse(kEventMouseDragged, g_gesture == kOneItem ? GetMBarHeight() + 24 : kHeight - 1);
		return;
	}
	switch (g_gesture)
	{
		case kToTheEnd:
			// the last item comes to where the arrow was
			if (now.itemUnderMouse == kItems || now.virtualMenuBottom <= kHeight)
			{
				mouse(kEventMouseDragged, kHeight - 10);
				mouse(kEventMouseUp, kHeight - 10);
			}
			break;
		case kBackToTheTop:
			if (g_step < 12)
				break;
			if (g_step == 12)
			{
				CHECK(now.virtualMenuTop < g_top - 32, "the menu moved from %d to %d", (int) g_top, (int) now.virtualMenuTop);
				mouse(kEventMouseDragged, GetMBarHeight() + 6);
			}
			else if (now.virtualMenuTop == g_top)
			{
				mouse(kEventMouseDragged, GetMBarHeight() + 6);
				mouse(kEventMouseUp, GetMBarHeight() + 6);
			}
			break;
		case kKeys:
			// up from no item: the last one; down again: the first one; then the 30th
			if (g_step == 2)
				key(0x7E);
			else if (g_step == 4)
			{
				CHECK(now.itemSelected == kItems && now.itemRect.bottom <= kHeight && now.virtualMenuTop < g_top, "item %d at %d, menu at %d", now.itemSelected,
					now.itemRect.bottom, (int) now.virtualMenuTop);
				key(0x7D);
			}
			else if (g_step == 6)
			{
				CHECK(now.itemSelected == 1 && now.virtualMenuTop == g_top, "item %d, menu at %d", now.itemSelected, (int) now.virtualMenuTop);
				for (int i = 1; i < 30; i++)
					key(0x7D);
			}
			else if (g_step == 9)
			{
				CHECK(now.itemSelected == 30 && now.itemRect.top > GetMBarHeight() && now.itemRect.bottom < kHeight - 16, "item %d from %d to %d",
					now.itemSelected, now.itemRect.top, now.itemRect.bottom);
				key(0x24);
			}
			break;
		case kOneItem:
			CHECK(now.virtualMenuTop == g_top, "the menu moved with the pointer on an item");
			mouse(kEventMouseUp, GetMBarHeight() + 24);
			break;
		case kReleaseOnArrow:
			mouse(kEventMouseUp, kHeight - 8);
			break;
	}
}

static long run(enum Gesture gesture)
{
	EventLoopTimerRef timer;
	Point title = { 8, kX };

	g_gesture = gesture;
	g_step = 0;
	InstallEventLoopTimer(GetMainEventLoop(), 0.3, 0.1, NewEventLoopTimerUPP(step), NULL, &timer);
	long choice = MenuSelect(title);
	RemoveEventLoopTimer(timer);
	FlushEventQueue(GetMainEventQueue());
	HiliteMenu(0);
	CHECK(g_step > 0, "no menu opened");
	return choice;
}

static bool chose(long choice, int item)
{
	return HiWord(choice) == kMenu && LoWord(choice) == item;
}

int main(void)
{
	OSStatus (*begin)(SInt16, SInt16, SInt16, const char*, const Pattern*, Boolean) =
		(OSStatus (*)(SInt16, SInt16, SInt16, const char*, const Pattern*, Boolean)) dlsym(RTLD_DEFAULT, "_HIClassicScreenBegin");
	long choice;

	alarm(120);
	if (!begin || begin(kWidth, kHeight, 1, "menu scrolling", NULL, false) != noErr || SetDepth(GetMainDevice(), 1, 0, 0) != noErr)
	{
		printf("FAIL: no black and white classic screen\n");
		return 1;
	}
	// the first menu is the one that gets the items of the system
	InsertMenu(NewMenu(kMenu - 1, "\pA"), 0);
	MenuRef menu = NewMenu(kMenu, "\pLong");
	for (int i = 1; i <= kItems; i++)
	{
		Str255 text;

		text[0] = (unsigned char) sprintf((char*) text + 1, "Item %d", i);
		AppendMenuItemText(menu, text);
	}
	InsertMenu(menu, 0);
	DrawMenuBar();

	choice = run(kOneItem);
	CHECK(chose(choice, 2), "the second item: %lx", choice);
	choice = run(kToTheEnd);
	CHECK(chose(choice, kItems), "the last item: %lx", choice);
	choice = run(kBackToTheTop);
	CHECK(chose(choice, 1), "the first item again: %lx", choice);
	choice = run(kKeys);
	CHECK(chose(choice, 30), "the item found with the keys: %lx", choice);
	choice = run(kReleaseOnArrow);
	CHECK(HiWord(choice) == 0, "the button was released on the arrow: %lx", choice);

	printf(g_failures ? "FAIL classic_screen_menu_scrolling\n" : "PASS classic_screen_menu_scrolling\n");
	return g_failures != 0;
}
#endif
