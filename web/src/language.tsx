import { createContext, useContext, useEffect, useState, type ReactNode } from 'react';
import * as Dropdown from '@radix-ui/react-dropdown-menu';
import { ChevronDown } from 'lucide-react';
import { Button } from './ui';
import japanese from './ja.json';

type Language = 'en' | 'ja';
const LanguageContext = createContext<Language>('en');
const ChangeLanguage = createContext<(language: Language) => void>(() => {});
const storageKey = 'myagv:language';
const english = (text: string) => text;
const translateJapanese = (text: string) => Object.hasOwn(japanese, text) ? japanese[text as keyof typeof japanese] : text;

export function useTranslation() {
  return useContext(LanguageContext) === 'ja' ? translateJapanese : english;
}

export function LanguageProvider({ children }: { children: ReactNode }) {
  const [language, setLanguage] = useState<Language>(() => {
    try { return localStorage.getItem(storageKey) === 'ja' ? 'ja' : 'en'; }
    catch { return 'en'; }
  });
  useEffect(() => {
    document.documentElement.lang = language;
    try { localStorage.setItem(storageKey, language); } catch { /* Storage is optional. */ }
  }, [language]);
  return <ChangeLanguage.Provider value={setLanguage}><LanguageContext.Provider value={language}>{children}</LanguageContext.Provider></ChangeLanguage.Provider>;
}

export function LanguageMenu() {
  const language = useContext(LanguageContext);
  const change = useContext(ChangeLanguage);
  const label = language === 'ja' ? '表示言語：日本語' : 'Language: English';
  return <Dropdown.Root>
    <Dropdown.Trigger asChild><Button variant="ghost" aria-label={label} title={label} className="language-trigger">
      <span aria-hidden="true">{language === 'ja' ? '🇯🇵' : '🇬🇧'}</span><ChevronDown size={12} />
    </Button></Dropdown.Trigger>
    <Dropdown.Portal><Dropdown.Content className="menu" align="end" sideOffset={6}>
      <Dropdown.RadioGroup value={language} onValueChange={value => change(value === 'ja' ? 'ja' : 'en')}>
        <Dropdown.RadioItem className="menu-item" value="en" lang="en">🇬🇧 English <Dropdown.ItemIndicator>✓</Dropdown.ItemIndicator></Dropdown.RadioItem>
        <Dropdown.RadioItem className="menu-item" value="ja" lang="ja">🇯🇵 日本語 <Dropdown.ItemIndicator>✓</Dropdown.ItemIndicator></Dropdown.RadioItem>
      </Dropdown.RadioGroup>
    </Dropdown.Content></Dropdown.Portal>
  </Dropdown.Root>;
}
