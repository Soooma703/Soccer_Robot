#include "./config_manager.hpp"

# define DIR_CONFIG_LOG "log/"

namespace Config
{
	Element::Element(const std::string &key, const std::string &value, const std::string &comment) : key(key), value(value), comment(comment){
	}

	// ソートで使うオペレータ
	bool Element::operator<(const Element& right){
		return this->key < right.key;
	}

	// ソートで使うオペレータ
	bool Element::operator>(const Element& right){
		return this->key > right.key;
	}

	// キー名を返す
	std::string Element::getKey(){
		return key;
	}

	// 値を返す
	std::string Element::getValue(){
		return value;
	}

	// コメントを返す
	std::string Element::getComment(){
		return comment;
	}
	

	// コンストラクタ
	Section::Section(const std::string &name) : sectionName(name){
	}

	// ソートで使うオペレータ
	bool Section::operator<(const Section& right){
		return this->sectionName < right.sectionName;
	}

	// ソートで使うオペレータ
	bool Section::operator>(const Section& right){
		return this->sectionName > right.sectionName;
	}

	// Sectionに含まれているkeyがあれば返す
	Element* Section::getElement(const std::string &key){
		for (auto itr = elements.begin(); itr != elements.end(); ++itr) {
			if (itr->getKey() == key){
				int index = std::distance(elements.begin(), itr);
				return &elements[index];
			}
		}
		return NULL;
	}

	// Sectionに含まれているkeyがあれば削除する
	void Section::deleteElement(const std::string &key){
		auto itr = elements.begin();
		while (itr != elements.end()){
			if (itr->getKey() == key){
				itr = elements.erase(itr);
			}
			else{
				itr++;
			}
		}
	}

	// 文字列型のElementを追加する
	void Section::setKeyValueComment(const std::string &key, const std::string &value, const std::string &comment){
		deleteElement(key);
		Element tmp = Element(key, value, comment);
		elements.push_back(tmp);
	}

	// 浮動小数点型のElementを追加する（文字列にキャストして保存される）
	void Section::setKeyValueComment(const std::string &key, const float &value, const std::string &comment){
		setKeyValueComment(key, std::to_string(value), comment);
	}

	// 整数型のElementを追加する（文字列にキャストして保存される）
	void Section::setKeyValueComment(const std::string &key, const int &value, const std::string &comment){
		setKeyValueComment(key, std::to_string(value), comment);
	}

	// Section名を返す
	std::string Section::getSectionName(){
		return sectionName;
	}

	// Sectionに含まれているElementsを返す
	std::vector<Element> Section::getElements(){
		return elements;
	}

	// 指定したIniファイルを開く
	Manager::Manager(const std::string &path, const std::string &filename, bool noread){
		this->filepath = path;
		this->filename = filename;
		if (!noread){
			std::ifstream stream(filepath + filename);

			if (stream.is_open()){
				std::string buffer;
				std::string nameOfCurrent = "";
				Section *currentSection = NULL;

				while (std::getline(stream, buffer)){
					buffer.erase(std::remove(buffer.begin(), buffer.end(), ' '), buffer.end());
					if (buffer[0] == ';' || buffer[0] == '#') continue;
					if (buffer[0] == '['){
						nameOfCurrent = buffer.substr(buffer.find("[") + 1, buffer.find("]") - 1);
						currentSection = getSection(nameOfCurrent);
					}
					else{
						int equalsPosition = buffer.find('=');
						int commentPosition = buffer.find('#');
						int tabPosition = buffer.find('\t');
						int endOfValue = buffer.size();
						if (commentPosition < endOfValue) endOfValue = commentPosition;
						if (tabPosition     < endOfValue) endOfValue = tabPosition;

						std::string nameOfElement = buffer.substr(0, equalsPosition);
						std::string valueOfElement = buffer.substr(equalsPosition + 1, endOfValue - equalsPosition - 1);
						std::string commentOfElement = "";
						if (commentPosition>1)
							commentOfElement = buffer.substr(commentPosition + 1, buffer.size() - commentPosition - 1);

						if (currentSection != NULL && nameOfElement != "")
							currentSection->setKeyValueComment(nameOfElement, valueOfElement, commentOfElement);
					}
				}
			}
		}
		saveToFile(true); // 起動時点でのiniファイルを保存しておく
	}

	// 指定したIniファイルを上書き保存する
	void Manager::saveToFile(bool log){

		std::string tmp_path = filepath;
		std::string tmp_filename = filename;

		if (log == true) {
			tmp_path = filepath + DIR_CONFIG_LOG;
			int dotPosition = filename.find('.');
			tmp_filename = filename.substr(0, dotPosition) + "_" + datetime() + ".ini";
		}

		createDir(tmp_path);
		std::ofstream file(tmp_path + tmp_filename, std::ios::out | std::ios::trunc);
		std::sort(sections.begin(), sections.end());

		for (auto section : sections){
			std::vector<Element> elements = section.getElements();

			if (section.getSectionName() != "" && elements.size() > 0)
			{
				std::sort(elements.begin(), elements.end());
				file << "[" << section.getSectionName() << "] \n";
				for (auto &element : elements){
					file << element.getKey() << "=" << element.getValue() << "\t# " << element.getComment() << "\n";
				}
				file << "\n";
			}
		}
		file.close();
	}

	// 浮動小数点型のElementを追加する
	void Manager::set(const std::string &section, const std::string &key, const float &value, const std::string &comment){
		getSection(section)->setKeyValueComment(key, value, comment);
	}

	// 整数型のElementを追加する
	void Manager::set(const std::string &section, const std::string &key, const int &value, const std::string &comment){
		getSection(section)->setKeyValueComment(key, value, comment);
	}

	// 文字列型のElementを追加する
	void Manager::set(const std::string &section, const std::string &key, const std::string &value, const std::string &comment){
		getSection(section)->setKeyValueComment(key, value, comment);
	}

	// Elementの存在を確認する
	bool Manager::exists(const std::string &sectionName, const std::string &key){
		if (getStr(sectionName, key) != "")
			return true;
		else
			return false;
	}

	// 文字列型のElementを取得する
	std::string Manager::getStr(const std::string &sectionName, const std::string &key){
		Element *element = getSection(sectionName)->getElement(key);
		if (element != NULL)
			return element->getValue();
		else
			return "";
	}

	// 整数型のElementを取得する
	int Manager::getInt(const std::string &sectionName, const std::string &key){
		std::string tmp = getStr(sectionName, key);
		if (tmp != "")
			return atoi(tmp.c_str());
		else
			return 0;
	}

	// 浮動小数点型のElementを取得する
	float Manager::getFloat(const std::string &sectionName, const std::string &key){
		std::string tmp = getStr(sectionName, key);
		if (tmp != "")
			return (float)atof(getStr(sectionName, key).c_str());
		else
			return 0.0;
	}

	// 文字列型のElementを取得する
	std::string Manager::find_or_init(const std::string &sectionName, const std::string &key, std::string initialValue, const std::string &comment, bool overwrite){
		std::string tmp = getStr(sectionName, key);
		if (tmp != "" && overwrite == false)
			return tmp;
		else{
			set(sectionName, key, initialValue, comment);
			return initialValue;
		}
	}

	// 整数型のElementを取得する
	int Manager::find_or_init(const std::string &sectionName, const std::string &key, int initialValue, const std::string &comment, bool overwrite){
		std::string tmp = getStr(sectionName, key);
		if (tmp != "" && overwrite == false)
			return atoi(tmp.c_str());
		else{
			set(sectionName, key, initialValue, comment);
			return initialValue;
		}
	}

	// 浮動小数点型のElementを取得する
	float Manager::find_or_init(const std::string &sectionName, const std::string &key, float initialValue, const std::string &comment, bool overwrite){
		std::string tmp = getStr(sectionName, key);
		if (tmp != "" && overwrite == false)
			return (float)atof(getStr(sectionName, key).c_str());
		else{
			set(sectionName, key, initialValue, comment);
			return initialValue;
		}
	}

	// 現在日時を返す
	std::string Manager::datetime()
	{
		struct tm newtime;
		time_t now = time(0);
		localtime_s(&newtime, &now);
		char buffer[80];

		strftime(buffer, 80, "%Y%m%d-%H%M%S", &newtime);
		return std::string(buffer);
	}

	// Sectionの名前のクラスを返す
	Section* Manager::getSection(const std::string &name){
		for (auto itr = sections.begin(); itr != sections.end(); ++itr) {
			if (itr->getSectionName() == name){
				int index = std::distance(sections.begin(), itr);
				return &sections[index];
			}
		}

		Section tmp = Section(name);
		sections.push_back(tmp);
		return &sections.back();
	}

	void Manager::createDir(const std::string &path){
		_mkdir(path.c_str());
	}
}