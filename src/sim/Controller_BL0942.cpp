#ifdef WINDOWS
#include "Controller_BL0942.h"
#include "Shape.h"
#include "Junction.h"
#include "Text.h"
#include "../cJSON/cJSON.h"

#include "sim_import.h"

void CControllerBL0942::onDrawn() {
	int currentPending = UART_GetDataSize();
	if (currentPending > 0) {
		return;
	}
	
	// Now you must do it by hand in simulation (or put in autoexec.bat)
	//CMD_ExecuteCommand("startDriver BL0942", 0);

	if (txt_voltage->isBeingEdited() == false) {
		realVoltage = txt_voltage->getFloat();
	}
	if (txt_power->isBeingEdited() == false) {
		realPower = txt_power->getFloat();
	}
	if (txt_current->isBeingEdited() == false) {
		realCurrent = txt_current->getFloat();
	}
	Sim_SendFakeBL0942Packet(realVoltage, realCurrent, realPower, 0);
}
class CControllerBase *CControllerBL0942::cloneController(class CShape *origOwner, class CShape *newOwner) {
	CControllerBL0942 *r = new CControllerBL0942();
	if (tx) {
		r->tx = newOwner->findShapeByName_r(tx->getName())->asJunction();
	}
	if (rx) {
		r->rx = newOwner->findShapeByName_r(rx->getName())->asJunction();
	}
	if (txt_voltage) {
		r->txt_voltage = newOwner->findShapeByName_r(txt_voltage->getName())->asText();
	}
	if (txt_current) {
		r->txt_current = newOwner->findShapeByName_r(txt_current->getName())->asText();
	}
	if (txt_power) {
		r->txt_power = newOwner->findShapeByName_r(txt_power->getName())->asText();
	}
	return r;
}

void CControllerBL0942::saveTo(struct cJSON *j_obj) {
	cJSON_AddStringToObject(j_obj, "voltage", this->txt_voltage->getText());
	cJSON_AddStringToObject(j_obj, "current", this->txt_current->getText());
	cJSON_AddStringToObject(j_obj, "power", this->txt_power->getText());
	if (this->txt_freq) {
		cJSON_AddStringToObject(j_obj, "frequency", this->txt_freq->getText());
	}
}
void CControllerBL0942::loadFrom(struct cJSON *j_obj) {
	cJSON *v = cJSON_GetObjectItemCaseSensitive(j_obj, "voltage");
	if (v) {
		this->txt_voltage->setText(v->valuestring);
	}
	cJSON *c = cJSON_GetObjectItemCaseSensitive(j_obj, "current");
	if (c) {
		this->txt_current->setText(c->valuestring);
	}
	cJSON *p = cJSON_GetObjectItemCaseSensitive(j_obj, "power");
	if (p) {
		this->txt_power->setText(p->valuestring);
	}
	cJSON *f = cJSON_GetObjectItemCaseSensitive(j_obj, "frequency");
	if (f) {
		this->txt_freq->setText(f->valuestring);
	}
}
#endif
